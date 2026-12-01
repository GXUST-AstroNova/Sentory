#include "ImuBiasStore.hpp"

#include "BoardConfigCodec.h"
#include "octospi.h"
#include "w25q.h"
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace imu_bias {
namespace {
// W25Q64 sectors 2 and 3. Sectors 0 and 1 are reserved for board selection.
constexpr std::uint32_t slots[] = {0x002000U, 0x003000U};
constexpr std::uint32_t magic = 0x42554D49U; // IMUB
constexpr std::uint32_t version = 1;
static_assert(slots[0] >= board_config::kSlotAddress[0] + W25Qxx::kSectorSize &&
              slots[0] >= board_config::kSlotAddress[1] + W25Qxx::kSectorSize);
static_assert(slots[0] % W25Qxx::kSectorSize == 0 && slots[1] % W25Qxx::kSectorSize == 0 &&
              slots[1] >= slots[0] + W25Qxx::kSectorSize &&
              slots[1] < W25Qxx::kFlashSize - W25Qxx::kSectorSize);

struct Record {
    std::uint32_t magic;
    std::uint32_t version;
    std::uint32_t sequence;
    GyroBias bias;
    std::uint32_t crc;
};
static_assert(offsetof(Record, crc) == 24 && sizeof(Record) == 28);
static_assert(sizeof(Record) <= W25Qxx::kPageSize);

std::uint32_t crc(const Record& record) {
    return board_config::Crc32(&record, offsetof(Record, crc));
}

bool validBias(const GyroBias& bias) {
    for (const auto rate : bias) {
        if (!std::isfinite(rate) || std::abs(rate) > max_stationary_gyro_rad_s) return false;
    }
    return true;
}

struct Slot {
    Record record{};
    bool read_ok{};
    bool valid{};
};

Slot readSlot(W25Qxx& flash, std::uint32_t address) {
    Slot slot{};
    auto& record = slot.record;
    slot.read_ok = flash.Read(reinterpret_cast<std::uint8_t*>(&record), address, sizeof(record)) ==
                   W25Qxx::Status::Ok;
    slot.valid = slot.read_ok && record.magic == magic && record.version == version &&
                 record.crc == crc(record) && validBias(record.bias);
    return slot;
}

bool preferSecond(const Slot& a, const Slot& b) {
    const std::uint32_t delta = b.record.sequence - a.record.sequence;
    return b.valid && (!a.valid || (delta != 0 && delta < (1U << 31)));
}
}

std::optional<GyroBias> Load() {
    W25Qxx flash(&hospi2);
    if (flash.Init() != W25Qxx::Status::Ok) return std::nullopt;
    const auto a = readSlot(flash, slots[0]);
    const auto b = readSlot(flash, slots[1]);
    if (preferSecond(a, b)) return b.record.bias;
    if (a.valid) return a.record.bias;
    return std::nullopt;
}

bool Save(const GyroBias& bias) {
    if (!validBias(bias)) return false;
    W25Qxx flash(&hospi2);
    if (flash.Init() != W25Qxx::Status::Ok) return false;
    const auto a = readSlot(flash, slots[0]);
    const auto b = readSlot(flash, slots[1]);
    if (!a.read_ok || !b.read_ok) return false;

    // Leave the newest valid slot intact until the replacement is verified.
    const bool use_a = !a.valid || preferSecond(a, b);
    const auto address = slots[use_a ? 0 : 1];
    const auto previous_sequence = use_a ? (b.valid ? b.record.sequence : 0U) : a.record.sequence;
    Record record{magic, version, previous_sequence + 1U, bias, 0};
    record.crc = crc(record);

    if (flash.EraseSector(address) != W25Qxx::Status::Ok ||
        flash.WritePage(reinterpret_cast<const std::uint8_t*>(&record), address, sizeof(record)) !=
            W25Qxx::Status::Ok) return false;

    const auto written = readSlot(flash, address);
    return written.valid && written.record.sequence == record.sequence && written.record.bias == bias;
}
}
