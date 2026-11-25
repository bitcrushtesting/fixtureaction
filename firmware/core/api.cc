#include "api.h"

#include <ArduinoJson.h>

#include <cmath>

#include "config.h"
#include "json_reader.h"
#include "thermocouple.h"

#ifndef FIXA_VERSION
#define FIXA_VERSION "dev"
#endif

namespace fixa {
namespace {

constexpr int kParseError = -32700;
constexpr int kInvalidRequest = -32600;
constexpr int kMethodNotFound = -32601;
constexpr int kInvalidParams = -32602;

int Code(ErrorKind kind) {
  switch (kind) {
    case ErrorKind::kInvalidParams: return kInvalidParams;
    case ErrorKind::kNotFound: return -32001;
    case ErrorKind::kInterlock: return -32003;
    case ErrorKind::kFailedPrecondition: return -32006;
    case ErrorKind::kLimit: return -32007;
    case ErrorKind::kHardware: return -32005;
  }
  return -32603;
}

const char* Name(ErrorKind kind) {
  switch (kind) {
    case ErrorKind::kInvalidParams: return "invalid_params";
    case ErrorKind::kNotFound: return "not_found";
    case ErrorKind::kInterlock: return "interlock";
    case ErrorKind::kFailedPrecondition: return "failed_precondition";
    case ErrorKind::kLimit: return "limit";
    case ErrorKind::kHardware: return "hardware";
  }
  return "";
}

const char* Name(Kind kind) {
  switch (kind) {
    case Kind::kDigital: return "digital";
    case Kind::kRelay: return "relay";
    case Kind::kAnalog: return "analog";
    case Kind::kFreq: return "freq";
    case Kind::kThermocouple: return "thermocouple";
    case Kind::kAdc: return "adc";
    case Kind::kInput: return "input";
  }
  return "";
}

const char* Name(Level level) {
  switch (level) {
    case Level::kLow: return "low";
    case Level::kHigh: return "high";
    case Level::kHighZ: return "z";
  }
  return "";
}

const char* Name(Shape shape) {
  switch (shape) {
    case Shape::kSine: return "sine";
    case Shape::kTriangle: return "triangle";
    case Shape::kSquare: return "square";
    case Shape::kSaw: return "saw";
  }
  return "";
}

const char* Name(FreqMode mode) {
  switch (mode) {
    case FreqMode::kOff: return "off";
    case FreqMode::kContinuous: return "continuous";
    case FreqMode::kPulses: return "pulses";
    case FreqMode::kSweep: return "sweep";
    case FreqMode::kQuadrature: return "quadrature";
  }
  return "";
}

Level GetLevel(Reader& r, const char* key, std::optional<Level> fallback = {}) {
  std::optional<size_t> index;
  if (fallback) index = static_cast<size_t>(*fallback);
  return static_cast<Level>(r.Choice(key, {"low", "high", "z"}, index));
}

uint8_t GetChannel(Reader& r, const Engine& engine) {
  const std::string name = r.Text("channel");
  if (r.failed()) return 0;
  if (auto ch = engine.Find(name)) return *ch;
  r.Problem("no channel " + Quote(name) + "; see system.channels", ErrorKind::kNotFound);
  return 0;
}

// The methods that are also allowed as sequence steps.
Result<Action> ParseAction(const Engine& e, std::string_view method, JsonVariantConst json,
                           bool& known) {
  known = true;
  auto done = [](Reader& r, Action a) -> Result<Action> {
    if (auto ok = r.status(); !ok) return std::unexpected(ok.error());
    return a;
  };
  if (method == "digital.set") {
    Reader r(json, {"channel", "level"});
    const uint8_t ch = GetChannel(r, e);
    return done(r, SetDigital{ch, GetLevel(r, "level")});
  }
  if (method == "digital.pulse") {
    Reader r(json, {"channel", "level", "width_ms", "count", "period_ms"});
    PulseDigital a{};
    a.ch = GetChannel(r, e);
    a.level = GetLevel(r, "level");
    a.width_ms = r.Uint("width_ms");
    a.count = r.Uint("count", 1);
    a.period_ms = r.Uint("period_ms", 0);
    return done(r, a);
  }
  if (method == "relay.set") {
    Reader r(json, {"channel", "closed"});
    const uint8_t ch = GetChannel(r, e);
    return done(r, SetRelay{ch, r.Bool("closed")});
  }
  if (method == "analog.set") {
    Reader r(json, {"channel", "volts"});
    const uint8_t ch = GetChannel(r, e);
    return done(r, SetAnalog{ch, r.Number("volts")});
  }
  if (method == "analog.wave") {
    Reader r(json, {"channel", "shape", "hz", "min_v", "max_v"});
    Wave a{};
    a.ch = GetChannel(r, e);
    a.shape = static_cast<Shape>(r.Choice("shape", {"sine", "triangle", "square", "saw"}));
    a.hz = r.Number("hz");
    a.min_v = r.Number("min_v");
    a.max_v = r.Number("max_v");
    return done(r, a);
  }
  if (method == "freq.start") {
    Reader r(json, {"channel", "hz", "duty", "pulses"});
    FreqStart a{};
    a.ch = GetChannel(r, e);
    a.hz = r.Number("hz");
    a.duty = r.Number("duty", 0.5);
    a.pulses = r.Uint("pulses", 0);
    return done(r, a);
  }
  if (method == "freq.sweep") {
    Reader r(json, {"channel", "from_hz", "to_hz", "duration_ms", "duty"});
    FreqSweep a{};
    a.ch = GetChannel(r, e);
    a.from_hz = r.Number("from_hz");
    a.to_hz = r.Number("to_hz");
    a.duration_ms = r.Uint("duration_ms");
    a.duty = r.Number("duty", 0.5);
    return done(r, a);
  }
  if (method == "freq.quadrature") {
    Reader r(json, {"channel", "hz", "reverse"});
    FreqQuadrature a{};
    a.ch = GetChannel(r, e);
    a.hz = r.Number("hz");
    a.reverse = r.Bool("reverse", false);
    return done(r, a);
  }
  if (method == "freq.stop") {
    Reader r(json, {"channel"});
    return done(r, FreqStop{GetChannel(r, e)});
  }
  if (method == "thermocouple.set") {
    Reader r(json, {"channel", "celsius", "cold_junction_c"});
    SetThermocouple a{};
    a.ch = GetChannel(r, e);
    a.celsius = r.Number("celsius");
    if (r.has("cold_junction_c")) a.cold_junction_c = r.Number("cold_junction_c");
    return done(r, a);
  }
  if (method == "thermocouple.ramp") {
    Reader r(json, {"channel", "to_c", "duration_ms"});
    RampThermocouple a{};
    a.ch = GetChannel(r, e);
    a.to_c = r.Number("to_c");
    a.duration_ms = r.Uint("duration_ms");
    return done(r, a);
  }
  if (method == "adc.capture") {
    Reader r(json, {"channel", "count", "every_ms"});
    StartCapture a{};
    a.ch = GetChannel(r, e);
    a.count = r.Uint("count");
    a.every_ms = r.Uint("every_ms", 1);
    return done(r, a);
  }
  if (method == "edge.start") {
    Reader r(json, {"channel", "duration_ms"});
    StartEdges a{};
    a.ch = GetChannel(r, e);
    a.duration_ms = r.Uint("duration_ms", 0);
    return done(r, a);
  }
  if (method == "edge.stop") {
    Reader r(json, {"channel"});
    return done(r, StopEdges{GetChannel(r, e)});
  }
  known = false;
  return Fail(ErrorKind::kInvalidParams, Quote(method) + " cannot be a step");
}

void WriteState(Engine& e, int ch, JsonObject out) {
  const ChannelDef& d = e.config().channels[ch];
  const ChannelState& s = e.state(ch);
  out["channel"] = d.id;
  if (s.fault) out["fault"] = true;
  if (const auto& alias = e.profile().channels[ch].alias; !alias.empty()) out["alias"] = alias;
  switch (d.kind) {
    case Kind::kDigital:
      out["level"] = Name(s.level);
      out["pin"] = e.ReadDigital(ch) ? "high" : "low";
      if (s.pulsing) out["pulses_left"] = s.pulses_left;
      break;
    case Kind::kRelay:
      out["closed"] = s.closed;
      break;
    case Kind::kAnalog:
      if (s.waving) {
        out["shape"] = Name(s.shape);
        out["hz"] = s.hz;
        out["min_v"] = s.min_v;
        out["max_v"] = s.max_v;
      } else {
        out["volts"] = s.volts;
      }
      break;
    case Kind::kThermocouple:
      out["celsius"] = s.celsius;
      out["cold_junction_c"] = s.cold_junction_c;
      out["emf_mv"] = s.emf_mv;
      if (s.ramping) out["to_c"] = s.to;
      break;
    case Kind::kFreq:
      out["mode"] = Name(s.mode);
      if (s.mode == FreqMode::kOff) break;
      out["hz"] = s.hz;
      out["duty"] = s.duty;
      if (s.mode == FreqMode::kPulses) out["pulses"] = s.pulses;
      if (s.mode == FreqMode::kSweep) out["to_hz"] = s.to;
      if (s.mode == FreqMode::kQuadrature) out["reverse"] = s.reverse;
      break;
    case Kind::kAdc:
      if (const AdcCapture& c = e.capture(ch); c.count > 0) {
        out["captured"] = c.codes.size();
        out["count"] = c.count;
      }
      break;
    case Kind::kInput: {
      out["pin"] = e.ReadDigital(ch) ? "high" : "low";
      const EdgeCapture& c = e.edges(ch);
      out["capturing"] = c.running;
      if (c.start != 0 || c.running) {
        out["rising"] = c.rising;
        out["falling"] = c.falling;
      }
      if (c.flooded) out["flooded"] = true;
      break;
    }
  }
}

Result<void> NoParams(JsonVariantConst params) { return Reader(params, {}).status(); }

Result<void> Methods(Api& api, JsonVariantConst params, JsonVariant out);

Result<void> Identify(Api& api, JsonVariantConst params, JsonVariant out) {
  if (auto ok = NoParams(params); !ok) return ok;
  out["id"] = "fixtureaction";
  out["fw"] = FIXA_VERSION;
  out["board"] = kBoardName;
  out["config"] = api.engine().config().name;
  out["config_source"] = api.config_source();
  if (!api.config_error().empty()) out["config_error"] = api.config_error();
  out["serial"] = api.serial();
  out["channels"] = api.engine().config().channels.size();
  return {};
}

Result<void> Channels(Api& api, JsonVariantConst params, JsonVariant out) {
  if (auto ok = NoParams(params); !ok) return ok;
  Engine& e = api.engine();
  JsonArray list = out["channels"].to<JsonArray>();
  int ch = 0;
  for (const ChannelDef& d : e.config().channels) {
    const ChannelConfig& c = e.profile().channels[ch++];
    JsonObject o = list.add<JsonObject>();
    o["channel"] = d.id;
    o["kind"] = Name(d.kind);
    if (!c.alias.empty()) o["alias"] = c.alias;
    const std::string& text = c.description.empty() ? d.description : c.description;
    if (!text.empty()) o["description"] = text;
    if (d.pin != kNoPin) o["pin"] = PinName(d.pin);
    if (d.out.device >= 0) o["device"] = e.config().devices[d.out.device].id;
    if (!c.enabled) o["enabled"] = false;
    if (d.kind == Kind::kThermocouple) o["couple"] = std::string(1, d.couple);
    if (d.monitor) o["monitor"] = true;
    if (d.kind != Kind::kDigital && d.kind != Kind::kRelay && d.kind != Kind::kInput) {
      o["min"] = c.min;
      o["max"] = c.max;
    }
    if (d.kind == Kind::kAnalog) o["wave"] = d.out.device < 0 && d.out.output <= 1;
    if (d.kind == Kind::kFreq) o["quadrature"] = d.pin_b != kNoPin;
  }
  return {};
}

Result<void> State(Api& api, JsonVariantConst params, JsonVariant out) {
  if (auto ok = NoParams(params); !ok) return ok;
  Engine& e = api.engine();
  out["uptime_ms"] = e.now_ms();
  out["lease_ms"] = e.lease_ms();
  out["last_safe_reason"] = e.last_safe_reason();
  out["sequence_running"] = e.sequence_running();
  JsonArray list = out["channels"].to<JsonArray>();
  for (size_t i = 0; i < e.config().channels.size(); ++i)
    WriteState(e, static_cast<int>(i), list.add<JsonObject>());
  return {};
}

Result<void> Ping(Api& api, JsonVariantConst params, JsonVariant out) {
  if (auto ok = NoParams(params); !ok) return ok;
  out["uptime_ms"] = api.engine().now_ms();
  return {};
}

Result<void> Safe(Api& api, JsonVariantConst params, JsonVariant out) {
  if (auto ok = NoParams(params); !ok) return ok;
  api.engine().MakeSafe("request");
  out["safe"] = true;
  return {};
}

Result<void> Lease(Api& api, JsonVariantConst params, JsonVariant out) {
  Reader r(params, {"ms"});
  const uint32_t ms = r.Uint("ms");
  if (ms != 0 && (ms < 500 || ms > 600'000)) r.Problem("'ms' must be 0 or 500 to 600000");
  if (auto ok = r.status(); !ok) return ok;
  api.engine().SetLease(ms);
  out["lease_ms"] = ms;
  return {};
}

Result<void> DigitalRead(Api& api, JsonVariantConst params, JsonVariant out) {
  Engine& e = api.engine();
  Reader r(params, {"channel"});
  const uint8_t ch = GetChannel(r, e);
  if (auto ok = r.status(); !ok) return ok;
  const Kind kind = e.config().channels[ch].kind;
  if (kind != Kind::kDigital && kind != Kind::kInput)
    return Fail(ErrorKind::kInvalidParams, "not a digital or input channel");
  WriteState(e, ch, out.to<JsonObject>());
  return {};
}

// The channel of a read request, which must be of this kind.
Result<uint8_t> Readable(const Engine& e, Reader& r, Kind kind) {
  const uint8_t ch = GetChannel(r, e);
  if (auto ok = r.status(); !ok) return std::unexpected(ok.error());
  if (e.config().channels[ch].kind != kind)
    return Fail(ErrorKind::kInvalidParams, std::string("not of type ") + Name(kind));
  if (!e.profile().channels[ch].enabled)
    return Fail(ErrorKind::kLimit, "disabled by the profile");
  return ch;
}

// 0.1 mV is below the noise; keeps long lists short.
double Round(double volts) { return std::round(volts * 1e4) / 1e4; }

Result<void> AdcRead(Api& api, JsonVariantConst params, JsonVariant out) {
  Engine& e = api.engine();
  Reader r(params, {"channel", "ms"});
  const uint32_t ms = r.Uint("ms", 20);
  auto ch = Readable(e, r, Kind::kAdc);
  if (!ch) return std::unexpected(ch.error());
  auto s = e.ReadAdc(*ch, ms);
  if (!s) return std::unexpected(s.error());
  out["channel"] = e.config().channels[*ch].id;
  out["volts"] = Round(s->mean);
  out["min_v"] = Round(s->min);
  out["max_v"] = Round(s->max);
  out["rms_v"] = Round(s->rms);
  out["ac_rms_v"] = Round(s->ac_rms);
  out["samples"] = s->samples;
  return {};
}

Result<void> AdcFetch(Api& api, JsonVariantConst params, JsonVariant out) {
  Engine& e = api.engine();
  Reader r(params, {"channel", "offset", "count"});
  const uint32_t offset = r.Uint("offset", 0);
  const uint32_t count = r.Uint("count", kMaxFetch);
  if (count > kMaxFetch) r.Problem("'count' must be at most 250");
  auto ch = Readable(e, r, Kind::kAdc);
  if (!ch) return std::unexpected(ch.error());
  const AdcCapture& c = e.capture(*ch);
  out["channel"] = e.config().channels[*ch].id;
  out["captured"] = c.codes.size();
  out["count"] = c.count;
  out["every_ms"] = c.every;
  JsonArray volts = out["volts"].to<JsonArray>();
  for (size_t i = offset; i < c.codes.size() && i < size_t{offset} + count; ++i)
    volts.add(Round(e.AdcVolts(*ch, c.codes[i])));
  return {};
}

Result<void> EdgeRead(Api& api, JsonVariantConst params, JsonVariant out) {
  Engine& e = api.engine();
  Reader r(params, {"channel", "offset", "count"});
  const uint32_t offset = r.Uint("offset", 0);
  const uint32_t count = r.Uint("count", 0);
  if (count > kMaxEdgeFetch) r.Problem("'count' must be at most 64");
  auto ch = Readable(e, r, Kind::kInput);
  if (!ch) return std::unexpected(ch.error());
  WriteState(e, *ch, out.to<JsonObject>());
  const EdgeCapture& c = e.edges(*ch);
  auto width = [&](const char* key, const std::optional<int64_t>& us) {
    if (us) out[key] = *us;
  };
  width("min_high_us", c.min_high);
  width("max_high_us", c.max_high);
  width("min_low_us", c.min_low);
  width("max_low_us", c.max_low);
  if (c.rising >= 2) {
    const double span = static_cast<double>(c.last_rise - c.first_rise);
    if (span > 0) {
      out["hz"] = (c.rising - 1) * 1e6 / span;
      out["duty"] = c.high_sum / span;
    }
  }
  if (c.rising + c.falling > 0) out["last_edge_us"] = c.last_edge - c.start;
  out["logged"] = c.log.size();
  if (count == 0) return {};
  JsonArray list = out["edges"].to<JsonArray>();
  for (size_t i = offset; i < c.log.size() && i < size_t{offset} + count; ++i) {
    JsonObject o = list.add<JsonObject>();
    o["us"] = static_cast<uint32_t>(c.log[i].us);
    o["to"] = c.log[i].high ? "high" : "low";
  }
  return {};
}

void WriteMeasurement(const Measurement& m, JsonVariant out) {
  const char* status = "none";
  switch (m.status) {
    case Measurement::Status::kNone: break;
    case Measurement::Status::kArming:
    case Measurement::Status::kRunning: status = "running"; break;
    case Measurement::Status::kDone: status = "done"; break;
    case Measurement::Status::kTimeout: status = "timeout"; break;
    case Measurement::Status::kAborted: status = "aborted"; break;
  }
  out["status"] = status;
  if (m.status == Measurement::Status::kDone) {
    out["latency_us"] = m.latency_us;
    const bool volts = m.response.type == Response::Type::kAbove ||
                       m.response.type == Response::Type::kBelow;
    out["resolution_us"] = volts ? kScanUs : 1;
  }
  if (!m.detail.empty()) out["detail"] = m.detail;
}

Result<void> MeasureLatency(Api& api, JsonVariantConst params, JsonVariant out) {
  Engine& e = api.engine();
  Reader r(params, {"stimulus", "response", "timeout_ms"});
  const uint32_t timeout = r.Uint("timeout_ms");
  for (const char* key : {"stimulus", "response"})
    if (!params[key].is<JsonObjectConst>()) r.Problem(std::string("'") + key + "' must be an object");
  if (auto ok = r.status(); !ok) return ok;

  Stimulus stimulus;
  JsonVariantConst sj = params["stimulus"];
  Reader sr(sj, {"method", "params", "channel", "edge", "pick"});
  if (sr.has("method")) {
    for (const char* key : {"channel", "edge", "pick"})
      if (sr.has(key)) sr.Problem("a stimulus is a method or an edge, not both");
    const std::string method = sr.Text("method");
    if (auto ok = sr.status(); !ok) return Fail(ok.error().kind, "stimulus: " + ok.error().message);
    bool known = false;
    auto action = ParseAction(e, method, sj["params"], known);
    if (!action) return Fail(action.error().kind, "stimulus: " + action.error().message);
    stimulus.action = *action;
  } else {
    if (sr.has("params")) sr.Problem("'params' needs a 'method'");
    stimulus.ch = GetChannel(sr, e);
    stimulus.edge = static_cast<EdgeKind>(sr.Choice("edge", {"rising", "falling", "any"}));
    stimulus.last = sr.Choice("pick", {"first", "last"}, 0) == 1;
    if (auto ok = sr.status(); !ok) return Fail(ok.error().kind, "stimulus: " + ok.error().message);
  }

  Response response;
  Reader rr(params["response"], {"channel", "edge", "quiet_ms", "above_v", "below_v"});
  response.ch = GetChannel(rr, e);
  const int kinds = rr.has("edge") + rr.has("quiet_ms") + rr.has("above_v") + rr.has("below_v");
  if (kinds != 1) rr.Problem("needs one of: edge, quiet_ms, above_v, below_v");
  if (rr.has("edge")) {
    response.edge = static_cast<EdgeKind>(rr.Choice("edge", {"rising", "falling", "any"}));
  } else if (rr.has("quiet_ms")) {
    response.type = Response::Type::kQuiet;
    response.quiet_ms = rr.Uint("quiet_ms");
  } else {
    response.type = rr.has("above_v") ? Response::Type::kAbove : Response::Type::kBelow;
    response.volts = rr.Number(rr.has("above_v") ? "above_v" : "below_v");
  }
  if (auto ok = rr.status(); !ok) return Fail(ok.error().kind, "response: " + ok.error().message);
  if (auto ok = e.Measure(std::move(stimulus), response, timeout); !ok) return ok;
  WriteMeasurement(e.measurement(), out);
  return {};
}

Result<void> MeasureResult(Api& api, JsonVariantConst params, JsonVariant out) {
  if (auto ok = NoParams(params); !ok) return ok;
  WriteMeasurement(api.engine().measurement(), out);
  return {};
}

Result<void> MeasureAbort(Api& api, JsonVariantConst params, JsonVariant out) {
  if (auto ok = NoParams(params); !ok) return ok;
  api.engine().AbortMeasurement("request");
  WriteMeasurement(api.engine().measurement(), out);
  return {};
}

Result<void> SequenceRun(Api& api, JsonVariantConst params, JsonVariant out) {
  Engine& e = api.engine();
  Reader r(params, {"steps", "repeat", "period_ms"});
  const uint32_t repeat = r.Uint("repeat", 1);
  const uint32_t period = r.Uint("period_ms", 0);
  if (!params["steps"].is<JsonArrayConst>()) r.Problem("'steps' must be an array");
  if (auto ok = r.status(); !ok) return ok;
  JsonArrayConst json = params["steps"];
  if (json.size() > kMaxSteps)
    return Fail(ErrorKind::kInvalidParams, "a sequence has 1 to 32 steps");
  std::vector<Step> steps;
  for (JsonVariantConst s : json) {
    const std::string at = "step " + std::to_string(steps.size()) + ": ";
    Reader sr(s, {"at_ms", "method", "params"});
    const uint32_t at_ms = sr.Uint("at_ms");
    const std::string method = sr.Text("method");
    if (auto ok = sr.status(); !ok) return Fail(ok.error().kind, at + ok.error().message);
    bool known = false;
    auto action = ParseAction(e, method, s["params"], known);
    if (!action) return Fail(action.error().kind, at + action.error().message);
    steps.push_back({at_ms, *action});
  }
  if (auto ok = e.RunSequence(std::move(steps), repeat, period); !ok) return ok;
  out["steps"] = json.size();
  out["duration_ms"] =
      static_cast<double>(repeat - 1) * period + json[json.size() - 1]["at_ms"].as<uint32_t>();
  return {};
}

Result<void> SequenceStatus(Api& api, JsonVariantConst params, JsonVariant out) {
  if (auto ok = NoParams(params); !ok) return ok;
  Engine& e = api.engine();
  out["running"] = e.sequence_running();
  if (e.sequence_running()) {
    out["next_step"] = e.sequence_step();
    out["round"] = e.sequence_round();
  }
  return {};
}

Result<void> SequenceAbort(Api& api, JsonVariantConst params, JsonVariant out) {
  if (auto ok = NoParams(params); !ok) return ok;
  api.engine().AbortSequence();
  out["running"] = false;
  return {};
}

void ProfileSummary(const Profile& p, JsonVariant out) {
  out["name"] = p.name;
  out["locked"] = p.lock;
  out["crc"] = p.crc;
  out["interlocks"] = p.interlocks.size();
}

Result<void> ProfileLoad(Api& api, JsonVariantConst params, JsonVariant out) {
  Engine& e = api.engine();
  const auto& channels = e.config().channels;
  Reader r(params, {"name", "lock", "channels", "interlocks"});
  Profile p = e.DefaultProfile();
  p.name = r.Text("name");
  p.lock = r.Bool("lock", false);
  std::string text;
  serializeJson(params, text);
  p.crc = Crc32(text);
  if (auto ok = r.status(); !ok) return ok;

  auto find_id = [&](std::string_view id) {
    for (size_t i = 0; i < channels.size(); ++i)
      if (id == channels[i].id) return static_cast<int>(i);
    return -1;
  };

  if (r.has("channels") && !params["channels"].is<JsonObjectConst>())
    return Fail(ErrorKind::kInvalidParams, "'channels' must be an object");
  for (JsonPairConst kv : params["channels"].as<JsonObjectConst>()) {
    const std::string id = kv.key().c_str();
    const int ch = find_id(id);
    if (ch < 0) return Fail(ErrorKind::kNotFound, "no channel " + Quote(id));
    const ChannelDef& d = channels[ch];
    ChannelConfig& c = p.channels[ch];
    Reader cr(kv.value(), {"alias", "description", "enabled", "min", "max", "safe"});
    c.alias = cr.Text("alias", "");
    c.description = cr.Text("description", "");
    c.enabled = cr.Bool("enabled", true);
    c.min = cr.Number("min", d.min);
    c.max = cr.Number("max", d.max);
    c.safe = GetLevel(cr, "safe", Level::kHighZ);
    if (cr.has("safe") && d.kind != Kind::kDigital)
      cr.Problem("'safe' is for digital channels only");
    const bool ranged = d.kind == Kind::kAnalog || d.kind == Kind::kFreq ||
                        d.kind == Kind::kThermocouple;
    if ((cr.has("min") || cr.has("max")) && !ranged)
      cr.Problem("'min' and 'max' are for analog, frequency and thermocouple channels");
    if (!(c.min >= d.min && c.max <= d.max && c.min <= c.max))
      cr.Problem("'min' and 'max' must lie within the range of the hardware");
    if (c.alias.size() > 31 || c.description.size() > 127)
      cr.Problem("alias (31) or description (127) too long");
    if (auto ok = cr.status(); !ok) return Fail(ok.error().kind, id + ": " + ok.error().message);
  }
  for (size_t i = 0; i < channels.size(); ++i) {
    const std::string& alias = p.channels[i].alias;
    if (alias.empty()) continue;
    bool taken = find_id(alias) >= 0;
    for (size_t k = 0; k < i; ++k) taken = taken || p.channels[k].alias == alias;
    if (taken) return Fail(ErrorKind::kInvalidParams, "alias '" + alias + "' is used twice");
  }

  if (r.has("interlocks") && !params["interlocks"].is<JsonArrayConst>())
    return Fail(ErrorKind::kInvalidParams, "'interlocks' must be an array");
  for (JsonVariantConst group : params["interlocks"].as<JsonArrayConst>()) {
    uint32_t mask = 0;
    int members = 0;
    for (JsonVariantConst name : group.as<JsonArrayConst>()) {
      const char* s = name.as<const char*>();
      const int ch = s ? find_id(s) : -1;
      if (ch < 0 || channels[ch].kind != Kind::kRelay)
        return Fail(ErrorKind::kInvalidParams, "interlocks must name relay channels like RLY1");
      mask |= 1u << ch;
      ++members;
    }
    if (members < 2)
      return Fail(ErrorKind::kInvalidParams, "an interlock needs at least two relays");
    if (p.interlocks.size() >= kMaxInterlocks)
      return Fail(ErrorKind::kInvalidParams, "too many interlocks");
    p.interlocks.push_back(mask);
  }

  if (auto ok = e.LoadProfile(std::move(p)); !ok) return ok;
  ProfileSummary(e.profile(), out);
  return {};
}

Result<void> ProfileGet(Api& api, JsonVariantConst params, JsonVariant out) {
  if (auto ok = NoParams(params); !ok) return ok;
  ProfileSummary(api.engine().profile(), out);
  return {};
}

// What is loaded, and which chips answer.
void ConfigSummary(Api& api, JsonVariant out) {
  Engine& e = api.engine();
  out["name"] = e.config().name;
  out["source"] = api.config_source();
  out["crc"] = e.config().crc;
  out["channels"] = e.config().channels.size();
  JsonArray devices = out["devices"].to<JsonArray>();
  for (const DeviceDef& d : e.config().devices) {
    JsonObject o = devices.add<JsonObject>();
    o["id"] = d.id;
    // An SPI device cannot tell.
    if (!e.config().buses[d.bus].spi) o["present"] = e.DevicePresent(d);
  }
}

Result<void> ConfigLoad(Api& api, JsonVariantConst params, JsonVariant out) {
  Reader r(params, {"config", "save"});
  const bool save = r.Bool("save", false);
  if (!params["config"].is<JsonObjectConst>()) r.Problem("'config' must be an object");
  if (auto ok = r.status(); !ok) return ok;
  auto config = ParseConfig(params["config"]);
  if (!config) return std::unexpected(config.error());
  Engine& e = api.engine();
  if (save && e.profile().lock)
    return Fail(ErrorKind::kFailedPrecondition, "the profile is locked: cannot save");
  const bool locked = e.profile().lock;
  if (auto ok = e.Configure(std::move(*config)); !ok) return ok;
  if (!locked) api.ConfigLoaded();
  if (save && !e.hal().StoreConfig(e.config().text))
    return Fail(ErrorKind::kHardware, "loaded, but saving failed");
  ConfigSummary(api, out);
  if (save) out["saved"] = true;
  return {};
}

Result<void> ConfigGet(Api& api, JsonVariantConst params, JsonVariant out) {
  if (auto ok = NoParams(params); !ok) return ok;
  ConfigSummary(api, out);
  out["config"] = serialized(api.engine().config().text);
  return {};
}

Result<void> ConfigErase(Api& api, JsonVariantConst params, JsonVariant out) {
  if (auto ok = NoParams(params); !ok) return ok;
  if (api.engine().profile().lock)
    return Fail(ErrorKind::kFailedPrecondition, "the profile is locked: cannot erase");
  // Writing stalls the chip.
  api.engine().MakeSafe("config");
  if (!api.engine().hal().StoreConfig({})) return Fail(ErrorKind::kHardware, "erasing failed");
  out["erased"] = true;
  return {};
}

Result<void> ConfigCapabilities(Api&, JsonVariantConst params, JsonVariant out) {
  if (auto ok = NoParams(params); !ok) return ok;
  WriteCapabilities(out);
  return {};
}

Result<void> BusScan(Api& api, JsonVariantConst params, JsonVariant out) {
  Reader r(params, {"bus"});
  const std::string id = r.Text("bus");
  if (auto ok = r.status(); !ok) return ok;
  for (const BusDef& bus : api.engine().config().buses) {
    if (bus.id != id || bus.spi) continue;
    JsonArray found = out["addresses"].to<JsonArray>();
    for (uint8_t a = 0x08; a < 0x78; ++a)
      if (api.engine().hal().I2cWrite(bus, a, {})) found.add(a);
    return {};
  }
  return Fail(ErrorKind::kNotFound, "no I2C bus " + Quote(id) + " is configured");
}

using Handler = Result<void> (*)(Api&, JsonVariantConst, JsonVariant);
struct Method {
  const char* name;
  const char* params;
  const char* description;
  Handler handler;  // null: an action
};

constexpr Method kMethods[] = {
    {"rpc.methods", "", "All methods with their parameters.", Methods},
    {"system.identify", "", "Firmware version, board and serial number.", Identify},
    {"system.ping", "", "Renews the lease.", Ping},
    {"system.channels", "", "All channels with kind, alias and permitted range.", Channels},
    {"system.state", "", "What every output is doing.", State},
    {"system.safe", "", "Relays open, digital safe level, analog 0 V, frequencies off.", Safe},
    {"system.lease", "ms", "Go safe when no request arrives for ms; 0 turns it off.", Lease},
    {"digital.set", "channel, level: low|high|z", "Drive or release a digital output.", nullptr},
    {"digital.pulse", "channel, level, width_ms, count?, period_ms?",
     "Pulses with 1 ms resolution, then back to the previous level.", nullptr},
    {"digital.read", "channel", "The level on the pin.", DigitalRead},
    {"relay.set", "channel, closed", "Switch a relay.", nullptr},
    {"analog.set", "channel, volts", "Constant voltage.", nullptr},
    {"analog.wave", "channel, shape: sine|triangle|square|saw, hz, min_v, max_v",
     "Periodic waveform.", nullptr},
    {"freq.start", "channel, hz, duty?, pulses?",
     "Square wave, continuous or an exact number of pulses.", nullptr},
    {"freq.sweep", "channel, from_hz, to_hz, duration_ms, duty?",
     "Linear sweep; stays at to_hz.", nullptr},
    {"freq.quadrature", "channel, hz, reverse?", "Simulated incremental encoder.", nullptr},
    {"freq.stop", "channel", "Output low.", nullptr},
    {"thermocouple.set", "channel, celsius, cold_junction_c?",
     "Simulated hot junction; the cold junction is the DUT's.", nullptr},
    {"thermocouple.ramp", "channel, to_c, duration_ms", "Linear ramp; stays at to_c.", nullptr},
    {"adc.read", "channel, ms?", "Mean, extremes and RMS of the next 1 to 100 ms (default 20).",
     AdcRead},
    {"adc.capture", "channel, count, every_ms?", "Record samples; event.done, then adc.fetch.",
     nullptr},
    {"adc.fetch", "channel, offset?, count?", "Up to 250 recorded samples.", AdcFetch},
    {"edge.start", "channel, duration_ms?", "Count and time the edges of an input.", nullptr},
    {"edge.stop", "channel", "Stop; the result stays.", nullptr},
    {"edge.read", "channel, offset?, count?",
     "Counts, frequency, duty, widths; with count also up to 64 of the first 128 edges.",
     EdgeRead},
    {"measure.latency",
     "stimulus: {method, params} or {channel, edge, pick?: first|last}, "
     "response: {channel, edge | quiet_ms | above_v | below_v}, timeout_ms",
     "Time from the stimulus to the response; event.measure, then measure.result.",
     MeasureLatency},
    {"measure.result", "", "Of the last measurement.", MeasureResult},
    {"measure.abort", "", "Stop the running measurement.", MeasureAbort},
    {"sequence.run", "steps: [{at_ms, method, params}], repeat?, period_ms?",
     "Timed commands, run on the board.", SequenceRun},
    {"sequence.status", "", "Whether a sequence is running.", SequenceStatus},
    {"sequence.abort", "", "Stop the sequence; outputs stay as they are.", SequenceAbort},
    {"profile.load", "name, lock?, channels?, interlocks?",
     "Aliases, limits and relay interlocks for a DUT. Goes safe first.", ProfileLoad},
    {"profile.get", "", "The loaded profile.", ProfileGet},
    {"config.load", "config, save?",
     "Pins, buses, devices, channels. Goes safe first and drops the profile.", ConfigLoad},
    {"config.get", "", "The active configuration.", ConfigGet},
    {"config.erase", "", "Forget the saved one; the built-in one is back after a reset.",
     ConfigErase},
    {"config.capabilities", "", "Which pins can do what.", ConfigCapabilities},
    {"bus.scan", "bus", "The addresses that answer on an I2C bus.", BusScan},
};

Result<void> Methods(Api&, JsonVariantConst params, JsonVariant out) {
  if (auto ok = NoParams(params); !ok) return ok;
  JsonArray list = out["methods"].to<JsonArray>();
  for (const Method& m : kMethods) {
    JsonObject o = list.add<JsonObject>();
    o["method"] = m.name;
    o["params"] = m.params;
    o["description"] = m.description;
  }
  return {};
}

Result<void> Dispatch(Api& api, const Method& m, JsonVariantConst params, JsonVariant out) {
  if (m.handler != nullptr) return m.handler(api, params, out);
  Engine& e = api.engine();
  bool known = false;
  auto action = ParseAction(e, m.name, params, known);
  if (!action) return std::unexpected(action.error());
  if (auto ok = e.Apply(*action); !ok) return ok;
  const uint8_t ch = std::visit([](const auto& a) { return a.ch; }, *action);
  WriteState(e, ch, out.to<JsonObject>());
  return {};
}

std::string Serialize(const JsonDocument& doc) {
  if (doc.overflowed()) {
    return R"({"jsonrpc":"2.0","id":null,"error":{"code":-32603,"message":"out of memory"}})";
  }
  std::string text;
  text.reserve(measureJson(doc) + 1);  // the newline
  serializeJson(doc, text);
  return text;
}

std::string ErrorResponse(JsonVariantConst id, int code, const std::string& message,
                          const char* kind) {
  JsonDocument doc;
  doc["jsonrpc"] = "2.0";
  doc["id"] = id;
  doc["error"]["code"] = code;
  doc["error"]["message"] = message;
  doc["error"]["data"]["kind"] = kind;
  return Serialize(doc);
}

std::string HandleOne(Api& api, JsonVariantConst request) {
  JsonVariantConst id = request["id"];
  const bool id_ok = id.isNull() || id.is<const char*>() || id.is<double>();
  const char* method = request["method"].as<const char*>();
  const char* version = request["jsonrpc"].as<const char*>();
  if (method == nullptr || !id_ok || version == nullptr || std::string_view(version) != "2.0") {
    return ErrorResponse(id_ok ? id : JsonVariantConst(), kInvalidRequest,
                         "not a JSON-RPC 2.0 request", "invalid_request");
  }
  const bool notification = id.isUnbound();
  api.engine().Touch();

  for (const Method& m : kMethods) {
    if (std::string_view(method) != m.name) continue;
    JsonDocument doc;
    doc["jsonrpc"] = "2.0";
    doc["id"] = id;
    JsonVariant result = doc["result"].to<JsonVariant>();
    auto ok = Dispatch(api, m, request["params"], result);
    if (notification) return {};
    if (!ok) {
      return ErrorResponse(id, Code(ok.error().kind), ok.error().message, Name(ok.error().kind));
    }
    return Serialize(doc);
  }
  if (notification) return {};
  return ErrorResponse(id, kMethodNotFound,
                       "no method " + Quote(method) + "; see rpc.methods",
                       "method_not_found");
}

}  // namespace

uint32_t Crc32(std::string_view text) {
  uint32_t crc = ~0u;
  for (const char c : text) {
    crc ^= static_cast<uint8_t>(c);
    for (int i = 0; i < 8; ++i) crc = (crc >> 1) ^ ((crc & 1) ? 0xEDB88320u : 0);
  }
  return ~crc;
}

void Api::Boot() {
  auto use = [this](std::string_view text, const char* source) {
    auto config = ParseConfig(text);
    if (!config) {
      config_error_ += std::string(config_error_.empty() ? "" : "; ") + source + ": " +
                       config.error().message;
      return false;
    }
    config_source_ = source;
    return engine_.Configure(std::move(*config)).has_value();
  };
  const std::string stored = engine_.hal().StoredConfig();
  if (!stored.empty() && use(stored, "stored")) return;
  use(kBuiltinConfig, "builtin");
}

std::string Api::Handle(std::string_view line) {
  JsonDocument doc;
  if (auto error = deserializeJson(doc, line.data(), line.size())) {
    if (error == DeserializationError::EmptyInput) return {};
    return ErrorResponse({}, kParseError, error.c_str(), "parse_error");
  }
  if (!doc.is<JsonArrayConst>()) return HandleOne(*this, doc.as<JsonVariantConst>());
  if (doc.size() == 0)
    return ErrorResponse({}, kInvalidRequest, "empty batch", "invalid_request");
  std::string out;
  for (JsonVariantConst request : doc.as<JsonArrayConst>()) {
    const std::string one = HandleOne(*this, request);
    if (!one.empty()) out += (out.empty() ? "[" : ",") + one;
  }
  if (!out.empty()) out += "]";
  return out;
}

std::string Api::NextNotification() {
  auto event = engine_.NextEvent();
  if (!event) return {};
  JsonDocument doc;
  doc["jsonrpc"] = "2.0";
  switch (event->type) {
    case Event::Type::kSafe:
      doc["method"] = "event.safe";
      doc["params"]["reason"] = event->detail;
      break;
    case Event::Type::kFault:
      doc["method"] = "event.fault";
      doc["params"]["channel"] = engine_.config().channels[event->channel].id;
      doc["params"]["error"] = event->detail;
      break;
    case Event::Type::kChannelDone:
      doc["method"] = "event.done";
      doc["params"]["channel"] = engine_.config().channels[event->channel].id;
      break;
    case Event::Type::kMeasured:
      doc["method"] = "event.measure";
      WriteMeasurement(engine_.measurement(), doc["params"].to<JsonObject>());
      break;
    case Event::Type::kSequenceDone:
      doc["method"] = "event.sequence";
      doc["params"]["ok"] = true;
      break;
    case Event::Type::kSequenceFailed:
      doc["method"] = "event.sequence";
      doc["params"]["ok"] = false;
      doc["params"]["error"] = event->detail;
      break;
  }
  doc["params"]["uptime_ms"] = engine_.now_ms();
  return Serialize(doc);
}

bool LineBuffer::Feed(char c) {
  if (c == '\n') return true;
  if (c == '\r') return false;
  if (overflow_) return false;
  // All at once: growing would need twice the memory.
  if (line_.capacity() < kMaxLine) line_.reserve(kMaxLine);
  if (line_.size() >= kMaxLine) {
    overflow_ = true;
    line_.clear();
    return false;
  }
  line_ += c;
  return false;
}

void LineBuffer::Clear() {
  line_.clear();
  overflow_ = false;
}

std::string OverflowResponse() {
  return ErrorResponse({}, kInvalidRequest, "request line too long", "invalid_request");
}

}  // namespace fixa
