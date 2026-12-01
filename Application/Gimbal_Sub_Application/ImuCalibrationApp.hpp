#pragma once

namespace ImuCalibrationApp {
enum class Status { Waiting, Collecting, Saved, Failed };

Status Init();
Status Loop();
}
