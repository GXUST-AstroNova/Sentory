#pragma once

class IrqGuard final {
public:
    IrqGuard() noexcept {}
    ~IrqGuard() {}
    IrqGuard(const IrqGuard&) = delete;
    IrqGuard& operator=(const IrqGuard&) = delete;
};
