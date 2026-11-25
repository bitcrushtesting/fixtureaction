// The stimulus engine: owns every output, enforces limits and interlocks, runs
// everything timed, and takes the fixture to its safe state. No hardware and
// no JSON in here.
#pragma once

#include <array>
#include <optional>
#include <string>
#include <vector>

#include "hal.h"
#include "types.h"

namespace fixa {

enum class FreqMode : uint8_t { kOff, kContinuous, kPulses, kSweep, kQuadrature };

// What a profile says about one channel.
struct ChannelConfig {
  std::string alias;
  std::string description;
  bool enabled = true;
  double min = 0;
  double max = 0;
  Level safe = Level::kHighZ;  // digital only
};

struct Profile {
  std::string name;
  bool lock = false;
  uint32_t crc = 0;
  std::array<ChannelConfig, kMaxChannels> channels;
  std::vector<uint32_t> interlocks;  // bit masks over channel numbers
};

struct ChannelState {
  // digital
  Level level = Level::kHighZ;
  bool pulsing = false;
  bool pulse_active = false;
  Level pulse_level = Level::kLow;
  Level idle_level = Level::kHighZ;
  uint32_t pulse_width = 0;
  uint32_t pulse_period = 0;
  uint32_t pulses_left = 0;
  uint32_t next_ms = 0;
  // analog and thermocouple: the output did not answer, and must go safe
  bool fault = false;
  bool safe_pending = false;
  // thermocouple
  double celsius = 0;
  double cold_junction_c = 25;
  double emf_mv = 0;
  bool ramping = false;
  // relay
  bool closed = false;
  bool was_closed = false;
  uint32_t opened_ms = 0;
  // analog
  double volts = 0;
  bool waving = false;
  Shape shape = Shape::kSine;
  double min_v = 0;
  double max_v = 0;
  // analog waveform and frequency
  double hz = 0;
  // frequency
  FreqMode mode = FreqMode::kOff;
  double duty = 0;
  uint32_t pulses = 0;
  bool reverse = false;
  double from = 0;  // sweep (Hz) or ramp (C)
  double to = 0;
  uint32_t start_ms = 0;
  uint32_t duration_ms = 0;
};

struct Step {
  uint32_t at_ms;
  Action action;
};

struct Event {
  enum class Type : uint8_t { kSafe, kChannelDone, kSequenceDone, kSequenceFailed, kFault };
  Type type;
  int channel = -1;
  std::string detail;
};

class Engine {
 public:
  // Has no channels until Configure.
  Engine(Hal& hal);

  // Goes safe, then replaces all channels. Refused while a profile is locked.
  Result<void> Configure(Config config);
  const Config& config() const { return config_; }
  bool DevicePresent(const DeviceDef& device);
  Hal& hal() { return hal_; }
  const Profile& profile() const { return profile_; }
  const ChannelState& state(int ch) const { return states_[ch]; }
  // By id or alias.
  std::optional<uint8_t> Find(std::string_view name) const;

  // Checks that do not depend on what the outputs are doing.
  Result<void> Check(const Action& action) const;
  Result<void> Apply(const Action& action);
  bool ReadDigital(int ch) { return hal_.DigitalRead(config_.channels[ch]); }

  // Runs everything that is due. Call at least once per millisecond.
  void Tick();

  // All outputs to safe, sequence aborted. Idempotent.
  void MakeSafe(const char* reason);
  const std::string& last_safe_reason() const { return safe_reason_; }

  // The fixture goes safe if Touch is not called for `ms`. 0 turns it off.
  void SetLease(uint32_t ms);
  uint32_t lease_ms() const { return lease_ms_; }
  void Touch() { touched_ms_ = now_ = hal_.NowMs(); }

  Result<void> LoadProfile(Profile profile);
  // A profile with no restrictions, hardware limits only.
  Profile DefaultProfile() const;

  Result<void> RunSequence(std::vector<Step> steps, uint32_t repeat, uint32_t period_ms);
  void AbortSequence() { sequence_.clear(); }
  bool sequence_running() const { return !sequence_.empty(); }
  size_t sequence_step() const { return step_; }
  uint32_t sequence_round() const { return round_; }

  std::optional<Event> NextEvent();
  uint32_t now_ms() const { return now_; }

 private:
  const ChannelDef& def(int ch) const { return config_.channels[ch]; }
  int count() const { return static_cast<int>(config_.channels.size()); }
  void ApplySafeOutputs();
  void WriteLevel(int ch, Level level);
  uint16_t Code(int ch, double volts) const;
  // Remembers a fault if the output does not answer.
  Result<void> WriteAnalog(int ch, double volts);
  Result<void> WriteThermocouple(int ch, double celsius, double cold_junction_c);
  double ThermocoupleVolts(int ch, double celsius, double cold_junction_c) const;
  Result<void> CheckReach(int ch, double celsius, double cold_junction_c) const;
  void ApplySafeAnalog(int ch);
  void TickThermocouple(int ch);
  double SafeVolts(int ch) const;
  Result<void> CheckInterlock(int ch) const;
  Result<void> StartFreq(int ch, double hz, double duty, uint32_t pulses, bool sweep_update);
  void TickDigital(int ch);
  void TickFreq(int ch);
  void TickSequence();
  void Push(Event event);

  Result<void> Do(const SetDigital& a);
  Result<void> Do(const PulseDigital& a);
  Result<void> Do(const SetRelay& a);
  Result<void> Do(const SetAnalog& a);
  Result<void> Do(const Wave& a);
  Result<void> Do(const FreqStart& a);
  Result<void> Do(const FreqSweep& a);
  Result<void> Do(const FreqQuadrature& a);
  Result<void> Do(const FreqStop& a);
  Result<void> Do(const SetThermocouple& a);
  Result<void> Do(const RampThermocouple& a);

  Hal& hal_;
  Config config_;
  Profile profile_;
  std::array<ChannelState, kMaxChannels> states_{};
  uint32_t now_;
  uint32_t retry_ms_ = 0;
  uint32_t lease_ms_ = 0;
  uint32_t touched_ms_ = 0;
  std::string safe_reason_ = "boot";
  std::vector<Step> sequence_;
  size_t step_ = 0;
  uint32_t round_ = 0;
  uint32_t rounds_ = 1;
  uint32_t round_period_ = 0;
  uint32_t round_start_ = 0;
  std::vector<Event> events_;
};

}  // namespace fixa
