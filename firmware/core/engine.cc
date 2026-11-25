#include "engine.h"

#include <algorithm>
#include <cmath>

#include "thermocouple.h"
#include "waveform.h"

namespace fixa {
namespace {

constexpr size_t kMaxEvents = 16;
constexpr uint32_t kRetryMs = 100;
constexpr uint32_t kRampStepMs = 20;

// Wrap-safe "a is at or after b".
bool Reached(uint32_t a, uint32_t b) { return static_cast<int32_t>(a - b) >= 0; }

// False for NaN too.
bool Within(double v, double lo, double hi) { return v >= lo && v <= hi; }

std::string Num(double v) {
  // Small formatter: newlib-nano printf has no float support.
  const bool negative = v < 0;
  const uint64_t milli = static_cast<uint64_t>(std::llround(std::abs(v) * 1000));
  std::string s = (negative ? "-" : "") + std::to_string(static_cast<uint32_t>(milli / 1000));
  const uint32_t frac = milli % 1000;
  if (frac != 0) {
    std::string f = std::to_string(1000 + frac).substr(1);
    while (f.back() == '0') f.pop_back();
    s += "." + f;
  }
  return s;
}

uint8_t ChannelOf(const Action& action) {
  return std::visit([](const auto& a) { return a.ch; }, action);
}

Kind KindOf(const Action& action) {
  if (std::holds_alternative<SetDigital>(action) || std::holds_alternative<PulseDigital>(action))
    return Kind::kDigital;
  if (std::holds_alternative<SetRelay>(action)) return Kind::kRelay;
  if (std::holds_alternative<SetAnalog>(action) || std::holds_alternative<Wave>(action))
    return Kind::kAnalog;
  if (std::holds_alternative<SetThermocouple>(action) ||
      std::holds_alternative<RampThermocouple>(action))
    return Kind::kThermocouple;
  return Kind::kFreq;
}

const char* KindName(Kind kind) {
  switch (kind) {
    case Kind::kDigital: return "a digital";
    case Kind::kRelay: return "a relay";
    case Kind::kAnalog: return "an analog";
    case Kind::kFreq: return "a frequency";
    case Kind::kThermocouple: return "a thermocouple";
  }
  return "";
}

}  // namespace

Engine::Engine(Hal& hal) : hal_(hal), now_(hal.NowMs()), touched_ms_(now_) {}

Result<void> Engine::Configure(Config config) {
  if (profile_.lock) {
    // Lets a restarted host load the configuration it finds already in force.
    if (config.crc == config_.crc) return {};
    return Fail(ErrorKind::kFailedPrecondition,
                "profile '" + profile_.name + "' is locked until the board is reset");
  }
  if (count() > 0) MakeSafe("config");
  config_ = std::move(config);
  hal_.Configure(config_);
  states_ = {};
  // The relays that were just opened may still be closed.
  for (ChannelState& s : states_) {
    s.was_closed = true;
    s.opened_ms = now_;
  }
  profile_ = DefaultProfile();
  ApplySafeOutputs();
  return {};
}

bool Engine::DevicePresent(const DeviceDef& device) {
  const BusDef& bus = config_.buses[device.bus];
  return bus.spi || hal_.I2cWrite(bus, device.address, {});
}

Profile Engine::DefaultProfile() const {
  Profile p;
  for (int i = 0; i < count(); ++i) {
    p.channels[i].min = def(i).min;
    p.channels[i].max = def(i).max;
  }
  return p;
}

std::optional<uint8_t> Engine::Find(std::string_view name) const {
  if (name.empty()) return std::nullopt;
  for (int i = 0; i < count(); ++i) {
    if (name == def(i).id || name == profile_.channels[i].alias) return static_cast<uint8_t>(i);
  }
  return std::nullopt;
}

Result<void> Engine::Check(const Action& action) const {
  const uint8_t ch = ChannelOf(action);
  if (ch >= count()) return Fail(ErrorKind::kNotFound, "no such channel");
  const ChannelDef& d = def(ch);
  const ChannelConfig& c = profile_.channels[ch];
  const std::string& id = d.id;
  if (d.kind != KindOf(action))
    return Fail(ErrorKind::kInvalidParams,
                id + " is " + KindName(d.kind) + " channel, not " + KindName(KindOf(action)) +
                    " channel");
  if (!c.enabled) return Fail(ErrorKind::kLimit, id + " is disabled by the profile");

  const std::string range = id + " allows " + Num(c.min) + " to " + Num(c.max);
  auto volts_ok = [&](double v) { return Within(v, c.min, c.max); };
  auto hz_ok = [&](double hz) { return Within(hz, c.min, c.max); };

  if (const auto* a = std::get_if<PulseDigital>(&action)) {
    if (a->width_ms < 1 || a->width_ms > kMaxDurationMs)
      return Fail(ErrorKind::kInvalidParams, "width_ms must be 1 to 86400000");
    if (a->count < 1) return Fail(ErrorKind::kInvalidParams, "count must be at least 1");
    if (a->count > 1 && (a->period_ms <= a->width_ms || a->period_ms > kMaxDurationMs))
      return Fail(ErrorKind::kInvalidParams, "period_ms must be greater than width_ms");
  } else if (const auto* a = std::get_if<SetAnalog>(&action)) {
    if (!volts_ok(a->volts)) return Fail(ErrorKind::kLimit, range + " V");
  } else if (const auto* a = std::get_if<Wave>(&action)) {
    if (d.out.device >= 0 || d.out.output > 1)
      return Fail(ErrorKind::kFailedPrecondition, id + " cannot generate waveforms");
    if (!volts_ok(a->min_v) || !volts_ok(a->max_v)) return Fail(ErrorKind::kLimit, range + " V");
    if (a->min_v > a->max_v)
      return Fail(ErrorKind::kInvalidParams, "min_v must not exceed max_v");
    if (!Within(a->hz, kMinWaveHz, kMaxWaveHz))
      return Fail(ErrorKind::kLimit, "waveform hz must be 0.1 to 5000");
  } else if (const auto* a = std::get_if<FreqStart>(&action)) {
    if (!hz_ok(a->hz)) return Fail(ErrorKind::kLimit, range + " Hz");
    if (!Within(a->duty, 0, 1)) return Fail(ErrorKind::kInvalidParams, "duty must be 0 to 1");
    if (a->pulses > 0) {
      if (a->hz > kMaxPulseHz)
        return Fail(ErrorKind::kLimit, "counted pulses are limited to 20000 Hz");
      if (a->duty <= 0 || a->duty >= 1)
        return Fail(ErrorKind::kInvalidParams, "counted pulses need a duty between 0 and 1");
    }
  } else if (const auto* a = std::get_if<FreqSweep>(&action)) {
    if (!hz_ok(a->from_hz) || !hz_ok(a->to_hz)) return Fail(ErrorKind::kLimit, range + " Hz");
    if (!Within(a->duty, 0, 1)) return Fail(ErrorKind::kInvalidParams, "duty must be 0 to 1");
    if (a->duration_ms < 1 || a->duration_ms > kMaxDurationMs)
      return Fail(ErrorKind::kInvalidParams, "duration_ms must be 1 to 86400000");
  } else if (const auto* a = std::get_if<FreqQuadrature>(&action)) {
    if (d.pin_b == kNoPin)
      return Fail(ErrorKind::kFailedPrecondition, id + " has no quadrature output");
    if (!hz_ok(a->hz)) return Fail(ErrorKind::kLimit, range + " Hz");
    if (!Within(a->hz, kMinQuadratureHz, kMaxQuadratureHz))
      return Fail(ErrorKind::kLimit, "quadrature hz must be 0.1 to 100000");
  } else if (const auto* a = std::get_if<SetThermocouple>(&action)) {
    if (!Within(a->celsius, c.min, c.max)) return Fail(ErrorKind::kLimit, range + " C");
    const double cj = a->cold_junction_c.value_or(states_[ch].cold_junction_c);
    if (!Within(cj, -40, 125))
      return Fail(ErrorKind::kLimit, "cold_junction_c must be -40 to 125");
    if (auto ok = CheckReach(ch, a->celsius, cj); !ok) return ok;
  } else if (const auto* a = std::get_if<RampThermocouple>(&action)) {
    if (!Within(a->to_c, c.min, c.max)) return Fail(ErrorKind::kLimit, range + " C");
    if (auto ok = CheckReach(ch, a->to_c, states_[ch].cold_junction_c); !ok) return ok;
    if (a->duration_ms < 1 || a->duration_ms > kMaxDurationMs)
      return Fail(ErrorKind::kInvalidParams, "duration_ms must be 1 to 86400000");
  }
  return {};
}

Result<void> Engine::CheckReach(int ch, double celsius, double cold_junction_c) const {
  const double v = ThermocoupleVolts(ch, celsius, cold_junction_c);
  // A step of tolerance: the ends of the range are rounded.
  const double step = def(ch).out.full_v / 4096;
  if (!Within(v, -step, def(ch).out.full_v + step))
    return Fail(ErrorKind::kLimit, def(ch).id + " cannot reach this with that cold junction");
  return {};
}

Result<void> Engine::Apply(const Action& action) {
  if (auto ok = Check(action); !ok) return ok;
  // Parsing takes milliseconds on the target: time starts now.
  now_ = hal_.NowMs();
  return std::visit([this](const auto& a) { return Do(a); }, action);
}

void Engine::WriteLevel(int ch, Level level) {
  states_[ch].level = level;
  hal_.DigitalWrite(def(ch), level);
}

Result<void> Engine::Do(const SetDigital& a) {
  states_[a.ch].pulsing = false;
  WriteLevel(a.ch, a.level);
  return {};
}

Result<void> Engine::Do(const PulseDigital& a) {
  ChannelState& s = states_[a.ch];
  // A pulse on top of a running one still returns to the level before both.
  if (!s.pulsing) s.idle_level = s.level;
  s.pulsing = true;
  s.pulse_active = true;
  s.pulse_level = a.level;
  s.pulse_width = a.width_ms;
  s.pulse_period = a.period_ms;
  s.pulses_left = a.count;
  s.next_ms = now_ + a.width_ms;
  WriteLevel(a.ch, a.level);
  return {};
}

Result<void> Engine::CheckInterlock(int ch) const {
  for (const uint32_t mask : profile_.interlocks) {
    if (!(mask & (1u << ch))) continue;
    for (int other = 0; other < count(); ++other) {
      if (other == ch || !(mask & (1u << other))) continue;
      const ChannelState& o = states_[other];
      const std::string pair = def(ch).id + " is interlocked with " + def(other).id;
      if (o.closed) return Fail(ErrorKind::kInterlock, pair + ", which is closed; open it first");
      if (o.was_closed && now_ - o.opened_ms < kRelayReleaseMs)
        return Fail(ErrorKind::kInterlock, pair + ", which opened less than 20 ms ago; retry");
    }
  }
  return {};
}

Result<void> Engine::Do(const SetRelay& a) {
  ChannelState& s = states_[a.ch];
  if (a.closed && !s.closed) {
    if (auto ok = CheckInterlock(a.ch); !ok) return ok;
  }
  if (!a.closed && s.closed) {
    s.was_closed = true;
    s.opened_ms = now_;
  }
  s.closed = a.closed;
  hal_.RelayWrite(def(a.ch), a.closed);
  return {};
}

uint16_t Engine::Code(int ch, double volts) const {
  const AnalogOut& o = def(ch).out;
  const double code = std::round((volts - o.zero_v) / (o.full_v - o.zero_v) * o.full_code);
  return static_cast<uint16_t>(std::clamp(code, 0.0, 4095.0));
}

Result<void> Engine::WriteAnalog(int ch, double volts) {
  const AnalogOut& o = def(ch).out;
  const uint16_t code = Code(ch, volts);
  ChannelState& s = states_[ch];
  if (o.device < 0) {
    hal_.AnalogWrite(o.output, code);
  } else {
    const DeviceDef& d = config_.devices[o.device];
    const BusDef& bus = config_.buses[d.bus];
    if (d.type == DeviceType::kMcp4725) {
      // Fast mode, normal power; the EEPROM is not touched.
      const uint8_t data[] = {static_cast<uint8_t>(code >> 8), static_cast<uint8_t>(code)};
      if (!hal_.I2cWrite(bus, d.address, data)) {
        if (!s.fault) Push({Event::Type::kFault, ch, d.id + " does not answer"});
        s.fault = true;
        return Fail(ErrorKind::kHardware, "device " + d.id + " does not answer");
      }
    } else {
      // Bit 15 output B, bit 13 gain 1, bit 12 on.
      const uint16_t word = static_cast<uint16_t>((o.output << 15) | (d.gain2 ? 0 : 1 << 13) |
                                                  (1 << 12) | code);
      const uint8_t data[] = {static_cast<uint8_t>(word >> 8), static_cast<uint8_t>(word)};
      hal_.SpiWrite(bus, d.cs, data);
    }
  }
  s.fault = false;
  s.safe_pending = false;
  return {};
}

Result<void> Engine::Do(const SetAnalog& a) {
  ChannelState& s = states_[a.ch];
  s.waving = false;
  if (auto ok = WriteAnalog(a.ch, a.volts); !ok) return ok;
  s.volts = a.volts;
  return {};
}

double Engine::ThermocoupleVolts(int ch, double celsius, double cold_junction_c) const {
  const ChannelDef& d = def(ch);
  const double emf =
      ThermocoupleMv(d.couple, celsius) - ThermocoupleMv(d.couple, cold_junction_c);
  return (emf - d.offset_mv) / (d.gain * 1000);
}

Result<void> Engine::WriteThermocouple(int ch, double celsius, double cold_junction_c) {
  const ChannelDef& d = def(ch);
  const double volts = ThermocoupleVolts(ch, celsius, cold_junction_c);
  if (auto ok = WriteAnalog(ch, volts); !ok) return ok;
  ChannelState& s = states_[ch];
  // What the steps of the DAC make of it.
  const double out = Code(ch, volts) / d.out.full_code * d.out.full_v;
  s.emf_mv = out * d.gain * 1000 + d.offset_mv;
  s.celsius = celsius;
  s.cold_junction_c = cold_junction_c;
  return {};
}

Result<void> Engine::Do(const SetThermocouple& a) {
  states_[a.ch].ramping = false;
  return WriteThermocouple(a.ch, a.celsius,
                           a.cold_junction_c.value_or(states_[a.ch].cold_junction_c));
}

Result<void> Engine::Do(const RampThermocouple& a) {
  ChannelState& s = states_[a.ch];
  s.ramping = true;
  s.from = s.celsius;
  s.to = a.to_c;
  s.start_ms = now_;
  s.next_ms = now_;
  s.duration_ms = a.duration_ms;
  return {};
}

void Engine::TickThermocouple(int ch) {
  ChannelState& s = states_[ch];
  if (!s.ramping || !Reached(now_, s.next_ms)) return;
  s.next_ms = now_ + kRampStepMs;
  const uint32_t elapsed = now_ - s.start_ms;
  const bool last = elapsed >= s.duration_ms;
  const double c =
      last ? s.to : s.from + (s.to - s.from) * elapsed / s.duration_ms;
  if (!WriteThermocouple(ch, c, s.cold_junction_c)) {
    MakeSafe("hardware");
  } else if (last) {
    s.ramping = false;
    Push({Event::Type::kChannelDone, ch, {}});
  }
}

Result<void> Engine::Do(const Wave& a) {
  auto timer = ComputeTimer(kTimerClockHz, 65535, a.hz * kWaveSamples);
  if (!timer) return std::unexpected(timer.error());
  std::array<uint16_t, kWaveSamples> codes;
  for (int i = 0; i < kWaveSamples; ++i) {
    const double v = ShapeValue(a.shape, i, kWaveSamples);
    codes[i] = Code(a.ch, a.min_v + v * (a.max_v - a.min_v));
  }
  hal_.AnalogWave(def(a.ch).out.output, codes, *timer);
  ChannelState& s = states_[a.ch];
  s.waving = true;
  s.shape = a.shape;
  s.hz = timer->actual_hz / kWaveSamples;
  s.min_v = a.min_v;
  s.max_v = a.max_v;
  return {};
}

Result<void> Engine::StartFreq(int ch, double hz, double duty, uint32_t pulses,
                               bool sweep_update) {
  auto timer = ComputeTimer(kTimerClockHz, def(ch).max_count, hz);
  if (!timer) return std::unexpected(timer.error());
  auto high = static_cast<uint32_t>(std::round(duty * timer->period));
  if (pulses > 0) high = std::clamp<uint32_t>(high, 1, timer->period - 1);
  ChannelState& s = states_[ch];
  const bool continuous = s.mode == FreqMode::kContinuous || s.mode == FreqMode::kSweep;
  // A glitch-free change has to wait for the running period to end. For slow
  // signals a restart is better than waiting.
  if (pulses == 0 && continuous && (sweep_update || s.hz >= 10)) {
    hal_.FreqRetune(def(ch).timer, *timer, high);
  } else {
    hal_.FreqStart(def(ch).timer, *timer, high, pulses);
  }
  s.hz = timer->actual_hz;
  s.duty = static_cast<double>(high) / timer->period;
  s.pulses = pulses;
  return {};
}

Result<void> Engine::Do(const FreqStart& a) {
  if (auto ok = StartFreq(a.ch, a.hz, a.duty, a.pulses, false); !ok) return ok;
  states_[a.ch].mode = a.pulses > 0 ? FreqMode::kPulses : FreqMode::kContinuous;
  return {};
}

Result<void> Engine::Do(const FreqSweep& a) {
  if (auto ok = StartFreq(a.ch, a.from_hz, a.duty, 0, false); !ok) return ok;
  ChannelState& s = states_[a.ch];
  s.mode = FreqMode::kSweep;
  s.from = a.from_hz;
  s.to = a.to_hz;
  s.duty = a.duty;
  s.start_ms = now_;
  s.duration_ms = a.duration_ms;
  return {};
}

Result<void> Engine::Do(const FreqQuadrature& a) {
  auto timer = ComputeTimer(kTimerClockHz, def(a.ch).max_count, 2 * a.hz);
  if (!timer) return std::unexpected(timer.error());
  hal_.FreqQuadrature(def(a.ch).timer, *timer, a.reverse);
  ChannelState& s = states_[a.ch];
  s.mode = FreqMode::kQuadrature;
  s.hz = timer->actual_hz / 2;
  s.duty = 0.5;
  s.pulses = 0;
  s.reverse = a.reverse;
  return {};
}

Result<void> Engine::Do(const FreqStop& a) {
  hal_.FreqStop(def(a.ch).timer);
  states_[a.ch].mode = FreqMode::kOff;
  states_[a.ch].hz = 0;
  return {};
}

double Engine::SafeVolts(int ch) const { return std::clamp(0.0, def(ch).min, def(ch).max); }

void Engine::ApplySafeAnalog(int ch) {
  ChannelState& s = states_[ch];
  const auto id = static_cast<uint8_t>(ch);
  s.ramping = false;
  // Keeps trying: an output that does not answer is not safe.
  s.safe_pending = def(ch).kind == Kind::kAnalog
                       ? !Do(SetAnalog{id, SafeVolts(ch)})
                       : !Do(SetThermocouple{id, def(ch).safe_c, def(ch).cold_junction_c});
}

void Engine::ApplySafeOutputs() {
  // Relays first: they carry the power.
  for (int i = 0; i < count(); ++i) {
    if (def(i).kind == Kind::kRelay) (void)Do(SetRelay{static_cast<uint8_t>(i), false});
  }
  for (int i = 0; i < count(); ++i) {
    const auto ch = static_cast<uint8_t>(i);
    switch (def(i).kind) {
      case Kind::kRelay: break;
      case Kind::kDigital: (void)Do(SetDigital{ch, profile_.channels[i].safe}); break;
      case Kind::kAnalog:
      case Kind::kThermocouple: ApplySafeAnalog(i); break;
      case Kind::kFreq: (void)Do(FreqStop{ch}); break;
    }
  }
}

void Engine::MakeSafe(const char* reason) {
  now_ = hal_.NowMs();
  AbortSequence();
  ApplySafeOutputs();
  safe_reason_ = reason;
  Push({Event::Type::kSafe, -1, reason});
}

void Engine::SetLease(uint32_t ms) {
  now_ = hal_.NowMs();
  lease_ms_ = ms;
  touched_ms_ = now_;
}

Result<void> Engine::LoadProfile(Profile profile) {
  if (profile_.lock) {
    // Lets a restarted host load the profile it finds already in force.
    if (profile.crc == profile_.crc) return {};
    return Fail(ErrorKind::kFailedPrecondition,
                "profile '" + profile_.name + "' is locked until the board is reset");
  }
  MakeSafe("profile");
  profile_ = std::move(profile);
  ApplySafeOutputs();
  return {};
}

Result<void> Engine::RunSequence(std::vector<Step> steps, uint32_t repeat, uint32_t period_ms) {
  if (sequence_running())
    return Fail(ErrorKind::kFailedPrecondition, "a sequence is already running");
  if (steps.empty() || steps.size() > kMaxSteps)
    return Fail(ErrorKind::kInvalidParams, "a sequence has 1 to 32 steps");
  if (repeat < 1) return Fail(ErrorKind::kInvalidParams, "repeat must be at least 1");
  for (size_t i = 0; i < steps.size(); ++i) {
    const std::string at = "step " + std::to_string(i) + ": ";
    if (steps[i].at_ms > kMaxDurationMs)
      return Fail(ErrorKind::kInvalidParams, at + "at_ms too large");
    if (i > 0 && steps[i].at_ms < steps[i - 1].at_ms)
      return Fail(ErrorKind::kInvalidParams, at + "at_ms must not decrease");
    if (auto ok = Check(steps[i].action); !ok)
      return Fail(ok.error().kind, at + ok.error().message);
  }
  if (repeat > 1 &&
      (period_ms < 1 || period_ms > kMaxDurationMs || period_ms < steps.back().at_ms))
    return Fail(ErrorKind::kInvalidParams,
                "repeating needs a period_ms that is at least the last at_ms");
  now_ = hal_.NowMs();
  sequence_ = std::move(steps);
  step_ = 0;
  round_ = 0;
  rounds_ = repeat;
  round_period_ = period_ms;
  round_start_ = now_;
  TickSequence();
  return {};
}

void Engine::Tick() {
  now_ = hal_.NowMs();
  if (lease_ms_ != 0 && now_ - touched_ms_ >= lease_ms_) {
    lease_ms_ = 0;
    MakeSafe("lease");
  }
  for (int i = 0; i < count(); ++i) {
    if (def(i).kind == Kind::kDigital) TickDigital(i);
    if (def(i).kind == Kind::kFreq) TickFreq(i);
    if (def(i).kind == Kind::kThermocouple) TickThermocouple(i);
  }
  if (Reached(now_, retry_ms_)) {
    retry_ms_ = now_ + kRetryMs;
    for (int i = 0; i < count(); ++i)
      if (states_[i].safe_pending) ApplySafeAnalog(i);
  }
  TickSequence();
}

void Engine::TickDigital(int ch) {
  ChannelState& s = states_[ch];
  while (s.pulsing && Reached(now_, s.next_ms)) {
    if (s.pulse_active) {
      s.pulse_active = false;
      WriteLevel(ch, s.idle_level);
      if (--s.pulses_left == 0) {
        s.pulsing = false;
        Push({Event::Type::kChannelDone, ch, {}});
        return;
      }
      s.next_ms += s.pulse_period - s.pulse_width;
    } else {
      s.pulse_active = true;
      WriteLevel(ch, s.pulse_level);
      s.next_ms += s.pulse_width;
    }
  }
}

void Engine::TickFreq(int ch) {
  ChannelState& s = states_[ch];
  if (s.mode == FreqMode::kPulses && hal_.FreqPulsesDone(def(ch).timer)) {
    (void)Do(FreqStop{static_cast<uint8_t>(ch)});
    Push({Event::Type::kChannelDone, ch, {}});
  } else if (s.mode == FreqMode::kSweep) {
    const uint32_t elapsed = now_ - s.start_ms;
    const double duty = s.duty;
    if (elapsed >= s.duration_ms) {
      (void)StartFreq(ch, s.to, duty, 0, true);
      s.mode = FreqMode::kContinuous;
      Push({Event::Type::kChannelDone, ch, {}});
    } else {
      const double f = static_cast<double>(elapsed) / s.duration_ms;
      (void)StartFreq(ch, s.from + f * (s.to - s.from), duty, 0, true);
      s.duty = duty;  // keep the requested value, not the rounded one
    }
  }
}

void Engine::TickSequence() {
  while (sequence_running()) {
    if (step_ < sequence_.size()) {
      if (!Reached(now_, round_start_ + sequence_[step_].at_ms)) return;
      if (auto ok = Apply(sequence_[step_].action); !ok) {
        const std::string detail = "step " + std::to_string(step_) + ": " + ok.error().message;
        Push({Event::Type::kSequenceFailed, -1, detail});
        MakeSafe("sequence");
        return;
      }
      ++step_;
    } else if (round_ + 1 < rounds_) {
      if (!Reached(now_, round_start_ + round_period_)) return;
      ++round_;
      step_ = 0;
      round_start_ += round_period_;
    } else {
      sequence_.clear();
      Push({Event::Type::kSequenceDone, -1, {}});
    }
  }
}

void Engine::Push(Event event) {
  if (events_.size() >= kMaxEvents) events_.erase(events_.begin());
  events_.push_back(std::move(event));
}

std::optional<Event> Engine::NextEvent() {
  if (events_.empty()) return std::nullopt;
  Event e = std::move(events_.front());
  events_.erase(events_.begin());
  return e;
}

}  // namespace fixa
