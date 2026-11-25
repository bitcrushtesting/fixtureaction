#include "config.h"

#include <algorithm>
#include <cmath>
#include <iterator>

#include "json_reader.h"
#include "thermocouple.h"

namespace fixa {
namespace {

constexpr Pin P(char port, int n) { return static_cast<Pin>((port - 'A') * 16 + n); }

// STM32G0B1RE, LQFP64. Not listed: PA2/PA3 (ST-LINK serial port), PA11/PA12
// (USB), PA13/PA14 (SWD), PC13 (Nucleo button), PC14/PC15 (crystal), PF.
bool IsGpio(Pin pin) {
  const char port = static_cast<char>('A' + pin / 16);
  const int n = pin % 16;
  switch (port) {
    case 'A': return n <= 1 || (n >= 4 && n <= 10) || n == 15;
    case 'B': return true;
    case 'C': return n <= 12;
    case 'D': return n <= 6 || n == 8 || n == 9;
  }
  return false;
}

constexpr Pin kAnalogPins[] = {P('A', 4), P('A', 5), P('A', 8), P('A', 9)};

struct FreqPin {
  Pin pin;
  Pin pin_b;
  uint32_t max_count;
};
constexpr FreqPin kFreqPins[] = {{P('A', 0), kNoPin, 0xFFFFFFFE},
                                 {P('A', 6), P('A', 7), 65535},
                                 {P('B', 8), kNoPin, 65535},
                                 {P('B', 9), kNoPin, 65535}};

struct AdcPin {
  Pin pin;
  uint8_t input;
};
constexpr AdcPin kAdcPins[] = {
    {P('A', 0), 0},  {P('A', 1), 1},  {P('A', 4), 4},   {P('A', 5), 5},   {P('A', 6), 6},
    {P('A', 7), 7},  {P('B', 0), 8},  {P('B', 1), 9},   {P('B', 2), 10},  {P('B', 10), 11},
    {P('B', 11), 15}, {P('B', 12), 16}, {P('C', 4), 17}, {P('C', 5), 18}};

struct BusPins {
  const char* id;
  bool spi;
  uint8_t index;
  Pin clock;
  Pin data;
};
constexpr BusPins kBusPins[] = {
    {"I2C1", false, 0, P('B', 6), P('B', 7)},   {"I2C1", false, 0, P('B', 8), P('B', 9)},
    {"I2C2", false, 1, P('B', 10), P('B', 11)}, {"I2C2", false, 1, P('B', 13), P('B', 14)},
    {"SPI1", true, 0, P('B', 3), P('B', 5)},    {"SPI1", true, 0, P('A', 5), P('A', 7)},
    {"SPI2", true, 1, P('B', 13), P('B', 15)},
};

class Parser {
 public:
  Result<Config> Parse(JsonVariantConst json) {
    Reader r(json, {"name", "vdd", "buses", "devices", "channels"});
    config_.name = r.Text("name");
    vdd_ = r.Number("vdd", 3.3);
    if (!(vdd_ >= 1.7 && vdd_ <= 3.6)) r.Problem("'vdd' must be 1.7 to 3.6");
    if (config_.name.empty() || config_.name.size() > 31)
      r.Problem("'name' must have 1 to 31 characters");
    for (const char* key : {"buses", "devices", "channels"})
      if (r.has(key) && !json[key].is<JsonArrayConst>())
        r.Problem(std::string("'") + key + "' must be an array");
    if (auto ok = r.status(); !ok) return std::unexpected(ok.error());
    if (auto ok = Each(json, "buses", 4, &Parser::Bus); !ok) return std::unexpected(ok.error());
    if (auto ok = Each(json, "devices", 16, &Parser::Device); !ok)
      return std::unexpected(ok.error());
    if (auto ok = Each(json, "channels", kMaxChannels, &Parser::Channel); !ok)
      return std::unexpected(ok.error());
    return std::move(config_);
  }

 private:
  Result<void> Each(JsonVariantConst json, const char* key, size_t limit,
                    Result<void> (Parser::*parse)(JsonVariantConst)) {
    JsonArrayConst list = json[key];
    if (list.size() > limit)
      return Fail(ErrorKind::kInvalidParams,
                  std::string("at most ") + std::to_string(limit) + " " + key);
    for (JsonVariantConst item : list) {
      if (auto ok = (this->*parse)(item); !ok) {
        const char* id = item["id"].as<const char*>();
        return Fail(ok.error().kind,
                    std::string(key) + " " + Quote(id ? id : "?") + ": " + ok.error().message);
      }
    }
    return {};
  }

  // The id, unique over everything, short and without surprises.
  std::string Id(Reader& r) {
    std::string id = r.Text("id");
    if (id.empty() || id.size() > 15) r.Problem("'id' must have 1 to 15 characters");
    for (const char c : id)
      if (!((c >= '0' && c <= '9') || (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') ||
            c == '_' || c == '-'))
        r.Problem("'id' may have letters, digits, '_' and '-'");
    if (std::ranges::find(ids_, id) != ids_.end()) r.Problem("'id' is used twice");
    ids_.push_back(id);
    return id;
  }

  // A pin that is free; it is taken from then on.
  Pin ClaimPin(Reader& r, const char* key) {
    const std::string text = r.Text(key);
    if (r.failed()) return kNoPin;
    int n = -1;
    if ((text.size() == 3 || text.size() == 4) && text[0] == 'P' && text[1] >= 'A' &&
        text[1] <= 'D') {
      n = 0;
      for (const char c : text.substr(2)) n = (c >= '0' && c <= '9' && n >= 0) ? n * 10 + c - '0' : -1;
      if (text.size() == 4 && text[2] == '0') n = -1;
    }
    if (n < 0 || n > 15 || !IsGpio(P(text[1], n))) {
      r.Problem("pin " + Quote(text) + " does not exist or is reserved");
      return kNoPin;
    }
    const Pin pin = P(text[1], n);
    if (used_ & (uint64_t{1} << pin)) r.Problem("pin " + text + " is used twice");
    used_ |= uint64_t{1} << pin;
    return pin;
  }

  template <typename T>
  static int FindId(const std::vector<T>& list, const std::string& id) {
    for (size_t i = 0; i < list.size(); ++i)
      if (list[i].id == id) return static_cast<int>(i);
    return -1;
  }

  Result<void> Bus(JsonVariantConst json) {
    Reader r(json, {"id", "scl", "sda", "sck", "mosi", "hz"});
    BusDef b;
    b.id = Id(r);
    b.spi = b.id == "SPI1" || b.id == "SPI2";
    b.index = !b.id.empty() && b.id.back() == '2' ? 1 : 0;
    if (!b.spi && b.id != "I2C1" && b.id != "I2C2")
      r.Problem("a bus is I2C1, I2C2, SPI1 or SPI2");
    if (r.has(b.spi ? "scl" : "sck") || r.has(b.spi ? "sda" : "mosi"))
      r.Problem(b.spi ? "SPI has sck and mosi" : "I2C has scl and sda");
    b.clock = ClaimPin(r, b.spi ? "sck" : "scl");
    b.data = ClaimPin(r, b.spi ? "mosi" : "sda");
    b.hz = r.Uint("hz", b.spi ? 4'000'000 : 400'000);
    if (auto ok = r.status(); !ok) return ok;
    bool possible = false;
    for (const BusPins& p : kBusPins)
      possible = possible || (b.id == p.id && b.clock == p.clock && b.data == p.data);
    if (!possible)
      return Fail(ErrorKind::kInvalidParams, "not on these pins; see config.capabilities");
    if (!b.spi && b.hz != 100'000 && b.hz != 400'000)
      return Fail(ErrorKind::kInvalidParams, "I2C 'hz' must be 100000 or 400000");
    if (b.spi && (b.hz < 250'000 || b.hz > 16'000'000))
      return Fail(ErrorKind::kInvalidParams, "SPI 'hz' must be 250000 to 16000000");
    config_.buses.push_back(std::move(b));
    return {};
  }

  Result<void> Device(JsonVariantConst json) {
    Reader r(json, {"id", "type", "bus", "address", "cs", "vref", "gain"});
    DeviceDef d;
    d.id = Id(r);
    d.type = static_cast<DeviceType>(r.Choice("type", {"mcp4725", "mcp4822", "mcp4922"}));
    const int bus = FindId(config_.buses, r.Text("bus"));
    const bool spi = d.type != DeviceType::kMcp4725;
    if (bus < 0) {
      r.Problem("there is no such bus");
    } else if (config_.buses[bus].spi != spi) {
      r.Problem(spi ? "needs an SPI bus" : "needs an I2C bus");
    }
    d.bus = static_cast<uint8_t>(std::max(bus, 0));
    if (spi) {
      if (r.has("address")) r.Problem("an SPI device has no 'address'");
      d.cs = ClaimPin(r, "cs");
    } else {
      if (r.has("cs")) r.Problem("an I2C device has no 'cs'");
      const uint32_t address = r.Uint("address");
      if (address < 0x60 || address > 0x67) r.Problem("'address' must be 96 to 103 (0x60-0x67)");
      d.address = static_cast<uint8_t>(address);
      for (const DeviceDef& o : config_.devices)
        if (o.type == d.type && o.bus == d.bus && o.address == d.address)
          r.Problem("another device has this address");
    }
    const uint32_t gain = r.Uint("gain", 1);
    if (gain < 1 || gain > 2 || (!spi && r.has("gain"))) r.Problem("'gain' is 1 or 2, SPI only");
    d.gain2 = gain == 2;
    if (d.type == DeviceType::kMcp4822) {
      if (r.has("vref")) r.Problem("the mcp4822 has an internal reference");
      d.full_v = 2.048 * gain;
    } else {
      d.full_v = r.Number("vref", vdd_) * gain;
      if (!(d.full_v > 0 && d.full_v <= 11)) r.Problem("'vref' out of range");
    }
    if (auto ok = r.status(); !ok) return ok;
    config_.devices.push_back(std::move(d));
    return {};
  }

  // `pin`, or `device` and `output`.
  void Output(Reader& r, ChannelDef& c) {
    if (r.has("pin") == r.has("device")) {
      r.Problem("needs either 'pin' or 'device'");
      return;
    }
    if (r.has("pin")) {
      c.pin = ClaimPin(r, "pin");
      const auto it = std::ranges::find(kAnalogPins, c.pin);
      if (it == std::end(kAnalogPins)) r.Problem("analog pins are PA4, PA5, PA8 and PA9");
      c.out.output = static_cast<uint8_t>(it - std::begin(kAnalogPins));
      c.out.full_v = vdd_;
      if (r.has("output")) r.Problem("'output' is for devices");
      return;
    }
    const int device = FindId(config_.devices, r.Text("device"));
    if (device < 0) {
      r.Problem("there is no such device");
      return;
    }
    const DeviceDef& d = config_.devices[device];
    const uint32_t output = r.Uint("output", 0);
    if (output > (d.type == DeviceType::kMcp4725 ? 0u : 1u)) r.Problem("no such 'output'");
    c.out.device = static_cast<int8_t>(device);
    c.out.output = static_cast<uint8_t>(output);
    c.out.full_code = 4096;
    c.out.full_v = d.full_v;
    for (const ChannelDef& o : config_.channels)
      if (o.out.device == device && o.out.output == output)
        r.Problem("the output of the device is used twice");
  }

  Result<void> Channel(JsonVariantConst json) {
    Reader type_only(json["type"].isUnbound() ? JsonVariantConst() : json,
                     {"id", "type", "description", "pin", "pin_b", "drive", "active", "device",
                      "output", "min", "max", "couple", "gain", "offset_mv", "cold_junction_c",
                      "safe_c", "offset_v", "pull", "monitor"});
    const auto kind = static_cast<Kind>(
        type_only.Choice("type", {"digital", "relay", "analog", "freq", "thermocouple", "adc", "input"}));
    if (auto ok = type_only.status(); !ok) return ok;
    switch (kind) {
      case Kind::kDigital: {
        Reader r(json, {"id", "type", "description", "pin", "drive"});
        ChannelDef c = Common(r, kind);
        c.pin = ClaimPin(r, "pin");
        c.open_drain = r.Choice("drive", {"push_pull", "open_drain"}, 0) == 1;
        return Add(r, std::move(c));
      }
      case Kind::kRelay: {
        Reader r(json, {"id", "type", "description", "pin", "active"});
        ChannelDef c = Common(r, kind);
        c.pin = ClaimPin(r, "pin");
        c.active_low = r.Choice("active", {"high", "low"}, 0) == 1;
        return Add(r, std::move(c));
      }
      case Kind::kAnalog: {
        Reader r(json, {"id", "type", "description", "pin", "device", "output", "min", "max"});
        ChannelDef c = Common(r, kind);
        Output(r, c);
        c.out.zero_v = r.Number("min", 0);
        c.out.full_v = r.Number("max", c.out.full_v);
        if (!(c.out.zero_v < c.out.full_v && c.out.zero_v >= -1000 && c.out.full_v <= 1000))
          r.Problem("'min' must be less than 'max'");
        c.min = c.out.zero_v;
        c.max = c.out.full_v;
        // A 12 bit DAC stops one step short of its reference.
        if (c.out.device >= 0) c.max -= (c.max - c.min) / 4096;
        return Add(r, std::move(c));
      }
      case Kind::kFreq: {
        Reader r(json, {"id", "type", "description", "pin", "pin_b"});
        ChannelDef c = Common(r, kind);
        c.pin = ClaimPin(r, "pin");
        if (r.has("pin_b")) c.pin_b = ClaimPin(r, "pin_b");
        const auto it = std::ranges::find(kFreqPins, c.pin, &FreqPin::pin);
        if (it == std::end(kFreqPins)) {
          r.Problem("frequency pins are PA0, PA6, PB8 and PB9");
        } else {
          c.timer = static_cast<uint8_t>(it - std::begin(kFreqPins));
          c.max_count = it->max_count;
          if (c.pin_b != kNoPin && c.pin_b != it->pin_b)
            r.Problem("quadrature is pin PA6 with pin_b PA7");
        }
        c.min = 0.1;
        c.max = 1e6;
        return Add(r, std::move(c));
      }
      case Kind::kThermocouple: {
        Reader r(json, {"id", "type", "description", "pin", "device", "output", "couple", "gain",
                        "offset_mv", "cold_junction_c", "safe_c"});
        ChannelDef c = Common(r, kind);
        Output(r, c);
        const std::string couple = r.Text("couple");
        if (couple.size() != 1 || !IsThermocouple(couple[0]))
          r.Problem("'couple' must be one of: B, E, J, K, N, R, S, T");
        c.gain = r.Number("gain");
        c.offset_mv = r.Number("offset_mv", 0);
        c.cold_junction_c = r.Number("cold_junction_c", 25);
        c.safe_c = r.Number("safe_c", c.cold_junction_c);
        if (!(c.gain > 0 && c.gain <= 10)) r.Problem("'gain' must be above 0, up to 10");
        if (!(c.offset_mv >= -1000 && c.offset_mv <= 1000)) r.Problem("'offset_mv' out of range");
        if (!(c.cold_junction_c >= -40 && c.cold_junction_c <= 125))
          r.Problem("'cold_junction_c' must be -40 to 125");
        if (r.failed()) return r.status();
        c.couple = couple[0];
        // What the circuit can reach.
        const double cj = ThermocoupleMv(c.couple, c.cold_junction_c);
        const double top = c.out.device >= 0 ? c.out.full_v * 4095 / 4096 : c.out.full_v;
        c.min = ThermocoupleCelsius(c.couple, cj + c.offset_mv);
        c.max = ThermocoupleCelsius(c.couple, cj + c.offset_mv + c.gain * top * 1000);
        if (c.max - c.min < 1) r.Problem("the output cannot reach any temperature");
        if (!(c.safe_c >= c.min - 0.01 && c.safe_c <= c.max + 0.01))
          r.Problem("'safe_c' cannot be reached by the output");
        return Add(r, std::move(c));
      }
      case Kind::kAdc: {
        Reader r(json, {"id", "type", "description", "pin", "monitor", "gain", "offset_v"});
        ChannelDef c = Common(r, kind);
        InputPin(r, c);
        const auto it = std::ranges::find(kAdcPins, c.pin, &AdcPin::pin);
        if (it == std::end(kAdcPins)) {
          r.Problem("not an ADC pin; see config.capabilities");
        } else {
          c.adc_input = it->input;
        }
        for (const ChannelDef& o : config_.channels) {
          if (o.kind != Kind::kAdc) continue;
          ++c.adc_slot;
          if (o.pin == c.pin) r.Problem("another channel monitors this pin");
        }
        c.gain = r.Number("gain", 1);
        c.offset_v = r.Number("offset_v", 0);
        if (!(std::abs(c.gain) >= 1e-3 && std::abs(c.gain) <= 1000))
          r.Problem("'gain' must be 0.001 to 1000, or negative");
        if (!(std::abs(c.offset_v) <= 1000)) r.Problem("'offset_v' out of range");
        c.min = std::min(c.offset_v, c.gain * vdd_ + c.offset_v);
        c.max = std::max(c.offset_v, c.gain * vdd_ + c.offset_v);
        return Add(r, std::move(c));
      }
      case Kind::kInput: {
        Reader r(json, {"id", "type", "description", "pin", "monitor", "pull"});
        ChannelDef c = Common(r, kind);
        InputPin(r, c);
        c.pull = static_cast<Pull>(r.Choice("pull", {"none", "up", "down"}, 0));
        if (c.monitor && c.pull != Pull::kNone) r.Problem("a monitor has no 'pull'");
        for (const ChannelDef& o : config_.channels)
          if (o.kind == Kind::kInput && o.pin % 16 == c.pin % 16)
            r.Problem("the chip cannot capture " + PinName(o.pin) + " (" + o.id + ") and " +
                      PinName(c.pin) + ": same pin number");
        return Add(r, std::move(c));
      }
    }
    return {};
  }

  // `pin`, or `monitor`: the id of a channel defined before.
  void InputPin(Reader& r, ChannelDef& c) {
    if (r.has("pin") == r.has("monitor")) {
      r.Problem("needs either 'pin' or 'monitor'");
      return;
    }
    if (r.has("pin")) {
      c.pin = ClaimPin(r, "pin");
      return;
    }
    c.monitor = true;
    const int other = FindId(config_.channels, r.Text("monitor"));
    if (other < 0) {
      r.Problem("'monitor' names no channel before this one");
      return;
    }
    const ChannelDef& o = config_.channels[other];
    c.pin = o.pin;
    const bool analog_pin = (o.kind == Kind::kAnalog || o.kind == Kind::kThermocouple) &&
                            o.out.device < 0 && o.out.output <= 1;
    const bool logic_pin =
        o.kind == Kind::kDigital || o.kind == Kind::kRelay || o.kind == Kind::kFreq;
    if (!(c.kind == Kind::kAdc ? analog_pin : logic_pin))
      r.Problem(c.kind == Kind::kAdc ? "an adc monitors outputs on PA4 and PA5"
                                     : "an input monitors digital, relay and freq channels");
  }

  ChannelDef Common(Reader& r, Kind kind) {
    ChannelDef c;
    c.id = Id(r);
    c.kind = kind;
    c.description = r.Text("description", "");
    if (c.description.size() > 127) r.Problem("'description' is too long");
    return c;
  }

  Result<void> Add(const Reader& r, ChannelDef c) {
    if (auto ok = r.status(); !ok) return ok;
    config_.channels.push_back(std::move(c));
    return {};
  }

  Config config_;
  double vdd_ = 3.3;
  uint64_t used_ = 0;
  std::vector<std::string> ids_;
};

}  // namespace

std::string PinName(Pin pin) {
  return std::string("P") + static_cast<char>('A' + pin / 16) + std::to_string(pin % 16);
}

Result<Config> ParseConfig(JsonVariantConst json) {
  auto config = Parser().Parse(json);
  if (!config) return config;
  serializeJson(json, config->text);
  if (config->text.size() > kMaxConfig)
    return Fail(ErrorKind::kInvalidParams, "configuration too long");
  config->crc = Crc32(config->text);
  return config;
}

Result<Config> ParseConfig(std::string_view text) {
  JsonDocument doc;
  if (auto error = deserializeJson(doc, text.data(), text.size()))
    return Fail(ErrorKind::kInvalidParams, std::string("not JSON: ") + error.c_str());
  return ParseConfig(doc.as<JsonVariantConst>());
}

void WriteCapabilities(JsonVariant out) {
  JsonArray gpio = out["digital_and_relay"].to<JsonArray>();
  for (int pin = 0; pin < 64; ++pin)
    if (IsGpio(static_cast<Pin>(pin))) gpio.add(PinName(static_cast<Pin>(pin)));
  JsonArray analog = out["analog"].to<JsonArray>();
  for (const Pin pin : kAnalogPins) {
    JsonObject o = analog.add<JsonObject>();
    o["pin"] = PinName(pin);
    o["source"] = pin == P('A', 4) || pin == P('A', 5) ? "dac" : "pwm";
  }
  JsonArray freq = out["freq"].to<JsonArray>();
  for (const FreqPin& p : kFreqPins) {
    JsonObject o = freq.add<JsonObject>();
    o["pin"] = PinName(p.pin);
    if (p.pin_b != kNoPin) o["pin_b"] = PinName(p.pin_b);
  }
  for (const AdcPin& p : kAdcPins) out["adc"].add(PinName(p.pin));
  out["input"] = "any digital pin; each pin number 0-15 once";
  JsonArray buses = out["buses"].to<JsonArray>();
  for (const BusPins& b : kBusPins) {
    JsonObject o = buses.add<JsonObject>();
    o["id"] = b.id;
    o[b.spi ? "sck" : "scl"] = PinName(b.clock);
    o[b.spi ? "mosi" : "sda"] = PinName(b.data);
  }
  for (const char* d : {"mcp4725", "mcp4822", "mcp4922"}) out["devices"].add(d);
}

}  // namespace fixa
