#pragma once

#include <array>

#include "types.h"

namespace fixa {

// Timer registers for the closest frequency a timer can make.
Result<TimerSetting> ComputeTimer(uint32_t clock_hz, uint32_t max_count, double hz);

// Value of one sample, 0..1.
double ShapeValue(Shape shape, int sample, int samples);

}  // namespace fixa
