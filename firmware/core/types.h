// Plain data types shared by the engine, the API and the hardware ports.
#pragma once

#include <cstddef>
#include <cstdint>
#include <expected>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <variant>
#include <vector>

namespace fixa {

enum class Kind : uint8_t { kDigital, kRelay, kAnalog, kFreq, kThermocouple, kAdc, kInput };
enum class DeviceType : uint8_t { kMcp4725, kMcp4822, kMcp4922 };
enum class Level : uint8_t { kLow, kHigh, kHighZ };
enum class Pull : uint8_t { kNone, kUp, kDown };
enum class EdgeKind : uint8_t { kRising, kFalling, kAny };
enum class Shape : uint8_t { kSine, kTriangle, kSquare, kSaw };

// A pin is port * 16 + number: PA0 is 0, PB0 is 16.
using Pin = uint8_t;
inline constexpr Pin kNoPin = 0xFF;

// Where an analog voltage comes from.
struct AnalogOut {
  int8_t device = -1;   // index into Config::devices; -1: on the chip
  uint8_t output = 0;   // of the device, or 0-3: DAC1, DAC2, PWM1, PWM2 of the chip
  double zero_v = 0;    // at code 0
  double full_v = 0;    // at code `full_code`
  double full_code = 4095;
};

struct BusDef {
  std::string id;
  bool spi = false;
  uint8_t index = 0;  // I2C1 and SPI1 are 0
  Pin clock = kNoPin;
  Pin data = kNoPin;
  uint32_t hz = 0;
};

struct DeviceDef {
  std::string id;
  DeviceType type;
  uint8_t bus = 0;      // index into Config::buses
  uint8_t address = 0;  // I2C
  Pin cs = kNoPin;      // SPI
  double full_v = 0;    // at code 4096
  bool gain2 = false;
};

// One output or input of the fixture. `min` and `max` are volts, hertz or degrees
// Celsius.
struct ChannelDef {
  std::string id;
  std::string description;
  Kind kind = Kind::kDigital;
  Pin pin = kNoPin;
  Pin pin_b = kNoPin;  // freq: quadrature B
  double min = 0;
  double max = 0;
  bool open_drain = false;  // digital
  bool active_low = false;  // relay
  AnalogOut out;            // analog, thermocouple
  // freq
  uint8_t timer = 0;
  uint32_t max_count = 65535;
  // thermocouple: EMF at the DUT = gain * output voltage + offset
  char couple = 'K';
  double gain = 1;
  double offset_mv = 0;
  double cold_junction_c = 25;
  double safe_c = 25;
  // adc: volts at the DUT = gain * volts at the pin + offset_v
  double offset_v = 0;
  uint8_t adc_input = 0;  // of the chip
  uint8_t adc_slot = 0;   // in a scan
  // input
  Pull pull = Pull::kNone;
  // adc, input: looks at the pin of another channel, which configures it
  bool monitor = false;
};

struct Config {
  std::string name;
  uint32_t crc = 0;
  std::string text;  // the JSON it was made from
  std::vector<BusDef> buses;
  std::vector<DeviceDef> devices;
  std::vector<ChannelDef> channels;
};

inline constexpr const char* kBoardName = "nucleo-g0b1re";
inline constexpr uint32_t kTimerClockHz = 64'000'000;
inline constexpr int kMaxChannels = 32;
inline constexpr size_t kMaxConfig = 8000;
inline constexpr int kMaxSteps = 32;
inline constexpr int kMaxInterlocks = 8;
inline constexpr uint32_t kMaxDurationMs = 24u * 3600 * 1000;
// Contacts count as open this long after the coil was released.
inline constexpr uint32_t kRelayReleaseMs = 20;
inline constexpr int kWaveSamples = 100;
inline constexpr double kMaxWaveHz = 5000;
inline constexpr double kMinWaveHz = 0.1;
// The pulse counter interrupt has to run once per period.
inline constexpr double kMaxPulseHz = 20000;
inline constexpr double kMaxQuadratureHz = 100000;
inline constexpr double kMinQuadratureHz = 0.1;

// All ADC channels are sampled together at this rate.
inline constexpr uint32_t kScanUs = 1000;
inline constexpr double kAdcFullCode = 65520;  // 16 times 12 bits
inline constexpr int kMaxAdc = 16;
inline constexpr uint32_t kMaxReadMs = 100;
inline constexpr size_t kMaxCaptureSamples = 2000;  // of all channels together
inline constexpr size_t kMaxFetch = 250;
inline constexpr size_t kMaxEdgeLog = 128;  // per channel
inline constexpr size_t kMaxEdgeFetch = 64;
// Of all inputs together; a faster signal would starve everything else.
inline constexpr uint32_t kMaxEdgesPerMs = 100;
inline constexpr uint32_t kMaxMeasureMs = 600'000;

enum class ErrorKind : uint8_t {
  kInvalidParams,
  kNotFound,
  kInterlock,
  kFailedPrecondition,
  kLimit,
  kHardware,
};

struct Error {
  ErrorKind kind;
  std::string message;
};

template <typename T>
using Result = std::expected<T, Error>;

inline std::unexpected<Error> Fail(ErrorKind kind, std::string message) {
  return std::unexpected(Error{kind, std::move(message)});
}

struct TimerSetting {
  uint32_t prescaler = 0;  // register value: divider - 1
  uint32_t period = 0;     // counts per period
  double actual_hz = 0;
};

// Everything that changes an output. Immediate commands and sequence steps use
// the same type, so both pass the same checks.
struct SetDigital { uint8_t ch; Level level; };
struct PulseDigital {
  uint8_t ch; Level level; uint32_t width_ms; uint32_t count; uint32_t period_ms;
};
struct SetRelay { uint8_t ch; bool closed; };
struct SetAnalog { uint8_t ch; double volts; };
struct Wave { uint8_t ch; Shape shape; double hz; double min_v; double max_v; };
struct FreqStart { uint8_t ch; double hz; double duty; uint32_t pulses; };
struct FreqSweep { uint8_t ch; double from_hz; double to_hz; uint32_t duration_ms; double duty; };
struct FreqQuadrature { uint8_t ch; double hz; bool reverse; };
struct FreqStop { uint8_t ch; };
struct SetThermocouple { uint8_t ch; double celsius; std::optional<double> cold_junction_c; };
struct RampThermocouple { uint8_t ch; double to_c; uint32_t duration_ms; };
struct StartCapture { uint8_t ch; uint32_t count; uint32_t every_ms; };
struct StartEdges { uint8_t ch; uint32_t duration_ms; };
struct StopEdges { uint8_t ch; };
using Action = std::variant<SetDigital, PulseDigital, SetRelay, SetAnalog, Wave, FreqStart,
                            FreqSweep, FreqQuadrature, FreqStop, SetThermocouple,
                            RampThermocouple, StartCapture, StartEdges, StopEdges>;

// What starts the clock of a latency measurement: an action of the fixture, or
// an edge the DUT makes.
struct Stimulus {
  std::optional<Action> action;
  uint8_t ch = 0;
  EdgeKind edge = EdgeKind::kAny;
  bool last = false;  // the last one before the response, not the first
};
// What stops it.
struct Response {
  enum class Type : uint8_t { kEdge, kQuiet, kAbove, kBelow };
  uint8_t ch = 0;
  Type type = Type::kEdge;
  EdgeKind edge = EdgeKind::kAny;
  uint32_t quiet_ms = 0;  // no edge for this long; counts from the last edge
  double volts = 0;
};

}  // namespace fixa
