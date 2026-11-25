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

// What was seen on an input. Times in microseconds of Engine::now_us.
struct EdgeCapture {
  struct Entry {
    uint32_t us : 31;  // since start, up to 35 minutes
    uint32_t high : 1;
  };
  bool running = false;
  bool flooded = false;
  int64_t start = 0;
  int64_t end = 0;       // planned, 0: none
  uint32_t rising = 0;
  uint32_t falling = 0;
  int64_t first_rise = 0;
  int64_t last_rise = 0;
  int64_t last_edge = 0;
  int64_t high_sum = 0;     // between first_rise and last_rise
  int64_t high_pending = 0;  // since last_rise
  std::optional<int64_t> min_high, max_high, min_low, max_low;
  std::vector<Entry> log;
};

struct AdcCapture {
  std::vector<uint16_t> codes;
  uint32_t count = 0;
  uint32_t every = 1;
  uint32_t in_group = 0;
  uint32_t group_sum = 0;
  int64_t start = 0;
  bool done() const { return codes.size() >= count; }
};

struct AdcStats {
  uint32_t samples = 0;
  double mean = 0, min = 0, max = 0, rms = 0, ac_rms = 0;
};

struct Measurement {
  enum class Status : uint8_t { kNone, kArming, kRunning, kDone, kTimeout, kAborted };
  Status status = Status::kNone;
  Stimulus stimulus;
  Response response;
  std::optional<int64_t> stimulus_us;
  std::optional<int64_t> last_edge_us;  // of the response channel
  int64_t started = 0;
  int64_t timeout = 0;
  int64_t latency_us = 0;
  std::string detail;
  bool active() const { return status == Status::kArming || status == Status::kRunning; }
};

struct Step {
  uint32_t at_ms;
  Action action;
};

struct Event {
  enum class Type : uint8_t { kSafe, kChannelDone, kSequenceDone, kSequenceFailed, kFault, kMeasured };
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

  // Waits for the samples of the next `ms`.
  Result<AdcStats> ReadAdc(int ch, uint32_t ms);
  const AdcCapture& capture(int ch) const { return captures_[ch]; }
  const EdgeCapture& edges(int ch) const { return edges_[ch]; }
  double AdcVolts(int ch, double code) const;
  // Microseconds since boot, does not wrap.
  int64_t now_us() const { return now_us_; }

  Result<void> Measure(Stimulus stimulus, Response response, uint32_t timeout_ms);
  void AbortMeasurement(const std::string& why);
  const Measurement& measurement() const { return measurement_; }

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
  int64_t Extend(uint32_t us) const;
  void TickInputs();
  void OnEdge(const Edge& edge);
  void OnScan(std::span<const uint16_t> codes, int64_t us);
  void FinishEdges(int ch);
  // Turns the interrupt of an input on if anybody needs it.
  void ArmEdge(int ch);
  bool MeasurementUses(int ch) const;
  Result<void> CheckNotThere(const Response& r) const;
  bool ResponseSeen(double volts) const;
  void Stimulate();
  void EndMeasurement(Measurement::Status status, std::string detail);
  void Respond(int64_t us);
  void TickMeasurement();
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
  Result<void> Do(const StartCapture& a);
  Result<void> Do(const StartEdges& a);
  Result<void> Do(const StopEdges& a);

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
  int64_t now_us_ = 0;
  int64_t action_us_ = 0;  // when the last action reached the hardware
  std::array<EdgeCapture, kMaxChannels> edges_;
  std::array<AdcCapture, kMaxChannels> captures_;
  std::array<int8_t, 16> line_channel_{};
  std::array<uint16_t, kMaxAdc> latest_{};
  std::optional<int64_t> latest_us_;
  int adc_count_ = 0;
  // ReadAdc in progress
  int reading_ = -1;
  int64_t read_from_ = 0;
  uint32_t read_samples_ = 0;
  uint64_t read_sum_ = 0;
  uint64_t read_squares_ = 0;
  uint16_t read_min_ = 0;
  uint16_t read_max_ = 0;
  Measurement measurement_;
};

}  // namespace fixa
