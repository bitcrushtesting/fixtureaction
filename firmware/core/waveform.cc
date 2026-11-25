#include "waveform.h"

#include <cmath>
#include <numbers>

namespace fixa {

Result<TimerSetting> ComputeTimer(uint32_t clock_hz, uint32_t max_count, double hz) {
  if (!(hz > 0)) return Fail(ErrorKind::kLimit, "frequency must be positive");
  const double total = clock_hz / hz;
  if (total < 2) return Fail(ErrorKind::kLimit, "frequency too high for the timer");
  const double prescaler = std::ceil(total / max_count) - 1;
  if (prescaler > 65535) return Fail(ErrorKind::kLimit, "frequency too low for the timer");
  TimerSetting t;
  t.prescaler = static_cast<uint32_t>(prescaler);
  const double period = std::round(total / (t.prescaler + 1.0));
  t.period = period > max_count ? max_count : static_cast<uint32_t>(period);
  t.actual_hz = clock_hz / ((t.prescaler + 1.0) * t.period);
  return t;
}

double ShapeValue(Shape shape, int sample, int samples) {
  const double phase = static_cast<double>(sample) / samples;
  switch (shape) {
    case Shape::kSine: return 0.5 + 0.5 * std::sin(2 * std::numbers::pi * phase);
    case Shape::kTriangle: return phase < 0.5 ? 2 * phase : 2 - 2 * phase;
    case Shape::kSquare: return phase < 0.5 ? 1 : 0;
    case Shape::kSaw: return static_cast<double>(sample) / (samples - 1);
  }
  return 0;
}

}  // namespace fixa
