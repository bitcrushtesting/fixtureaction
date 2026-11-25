# Protocol

JSON-RPC 2.0, one message per line (`\n`), over native USB (open it with
DTR set, as pyserial does) or the ST-LINK port (230400 8N1). Request lines are limited to 8192 bytes. Batches work.

```json
→ {"jsonrpc":"2.0","id":1,"method":"freq.start","params":{"channel":"FREQ1","hz":1000}}
← {"jsonrpc":"2.0","id":1,"result":{"channel":"FREQ1","mode":"continuous","hz":1000,"duty":0.5}}
```

`channel` is an id or an alias from the profile. Unknown parameters are refused, and so are values
out of range: nothing is clamped. A command returns the state the channel really has.

| Method | Params |
|---|---|
| `rpc.methods` | |
| `system.identify` / `system.channels` / `system.state` / `system.ping` | |
| `system.safe` | |
| `system.lease` | `ms`: 0 (off) or 500–600000. Any request renews it |
| `digital.set` | `channel`, `level`: `low`, `high`, `z` |
| `digital.pulse` | `channel`, `level`, `width_ms`, `count?`, `period_ms?` |
| `digital.read` | `channel` |
| `relay.set` | `channel`, `closed` |
| `analog.set` | `channel`, `volts` |
| `analog.wave` | `channel`, `shape`: `sine`, `triangle`, `square`, `saw`, `hz`, `min_v`, `max_v` |
| `freq.start` | `channel`, `hz`, `duty?` (0–1), `pulses?` (0: continuous; up to 20 kHz) |
| `freq.sweep` | `channel`, `from_hz`, `to_hz`, `duration_ms`, `duty?` |
| `freq.quadrature` | `channel`, `hz`, `reverse?` |
| `freq.stop` | `channel` |
| `thermocouple.set` | `channel`, `celsius`, `cold_junction_c?` (stays in effect) |
| `thermocouple.ramp` | `channel`, `to_c`, `duration_ms` |
| `adc.read` | `channel`, `ms?` (1–100, default 20): answers after that time |
| `adc.capture` | `channel`, `count`, `every_ms?` (mean of that many samples). 2000 samples in all |
| `adc.fetch` | `channel`, `offset?`, `count?` (up to 250) |
| `edge.start` | `channel`, `duration_ms?` |
| `edge.stop` | `channel` |
| `edge.read` | `channel`, `offset?`, `count?` (up to 64 of the first 128 edges, as `{us, to}`) |
| `measure.latency` | `stimulus`, `response`, `timeout_ms` (up to 600000), see below |
| `measure.result` / `measure.abort` | |
| `sequence.run` | `steps`: up to 32 of `{at_ms, method, params}`, `repeat?`, `period_ms?` |
| `sequence.status` / `sequence.abort` | |
| `profile.load` | `name`, `lock?`, `channels?`, `interlocks?` |
| `profile.get` | |
| `config.load` | `config` (see [configuration.md](configuration.md)), `save?` |
| `config.get` / `config.erase` / `config.capabilities` | |
| `bus.scan` | `bus`: an I2C bus |

Steps can be `digital.set`, `digital.pulse`, `adc.capture`, `edge.start`, `edge.stop`, and the `relay`,
`analog`, `freq` and `thermocouple` methods. They are all
checked before the sequence starts. Interlocks depend on the relays at that moment, so they are
checked when the step runs.

Changing a running frequency of 10 Hz or more takes effect at the next period boundary, without a
glitch. Slower ones restart at once. A period is low first, then high.

## Latency

`stimulus` is what starts the clock:

* `{"method", "params"}`: a step method, run at once. The clock starts when it reaches the pin or the
  bus of the DAC. A relay's contacts move milliseconds later.
* `{"channel", "edge", "pick?"}`: an edge (`rising`, `falling`, `any`) on an input channel; `pick` is
  `first` (default) or `last`, the last one before the response.

`response` is a `channel` and one of

* `edge`: an input, as above,
* `quiet_ms`: an input stops toggling. The response is its last edge, the one that no other follows
  for `quiet_ms`. A method is run only once the signal was seen alive,
* `above_v`, `below_v`: an adc channel. Refused if it is there already.

`measure.result` has `status`: `none`, `running`, `done`, `timeout` or `aborted`; when done,
`latency_us` and `resolution_us` (1, or 1000 for an adc); else `detail`. Going safe aborts a
measurement. One runs at a time. The fixture's own share is below 10 µs for pins; times are as
accurate as its oscillator, about 1 %.

## Edges

Captured by interrupt, with microsecond time stamps, at most 100 edges per millisecond on all inputs
together. An input that goes over it is turned off and reports `flooded`: what was counted is void.
High and low times below some 3 µs may not be told apart.

## Notifications

| Method | Params |
|---|---|
| `event.done` | `channel`: a pulse, counted train, sweep, ramp, capture or timed edge count ended |
| `event.measure` | as `measure.result` |
| `event.sequence` | `ok`, `error` |
| `event.safe` | `reason`: `request`, `profile`, `config`, `lease`, `usb`, `sequence`, `hardware` |
| `event.fault` | `channel`, `error`: an external device does not answer |

All carry `uptime_ms`. The board keeps the last 16 while no host is connected.

## Errors

The standard codes, and the kind as text in `error.data.kind`:

| Code | Kind |
|---|---|
| −32700 | `parse_error` |
| −32600 | `invalid_request` |
| −32601 | `method_not_found` |
| −32602 | `invalid_params` |
| −32001 | `not_found` |
| −32003 | `interlock` |
| −32005 | `hardware` |
| −32006 | `failed_precondition` |
| −32007 | `limit` |
