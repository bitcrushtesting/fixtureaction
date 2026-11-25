# Safe Kiln Controller

The first DUT: the safekiln board, rev A, on its pinned fixture. Pins, probes and series parts are
in [config.json](../examples/safekiln/config.json), what an agent may do in
[profile.json](../examples/safekiln/profile.json). Both are derived from the schematics; **nothing
here has been connected to a board yet**.

```sh
uv run fixtureaction-mcp --port /dev/cu.usbmodem1303 \
  --config examples/safekiln/config.json --profile examples/safekiln/profile.json
```

## Wiring

* Low voltage only: a 12 V dummy coil at J8, a resistor at J6. **No mains, no kiln.**
* `TP` numbers are the DUT's. The numbers on the fixture's own plate are different, and its header J1
  has a third numbering: wire by net name. LID_SENSE, VBIAS and the coil's 12 V side have no probe.
* Series resistors (1 kΩ) in all sense lines, so that neither side powers the other.
* **Thermocouples float**, each on an isolated module of its own, see below.
* `ct` drives CURR_SENSE directly: unplug the CT. 0 V, the safe state, is far from its 1.65 V idle.
* The contactor's 12 V through the lid: `lid` is a relay between the pins of J9.

`supply`, `lid`, `tc1_wire` and `tc2_wire` are open when safe: the DUT is off.

## Thermocouple modules

The MAX31856 biases TC− to about 0.7 V, so the simulator must float. One module per couple: a shared
one would tie the two TC− together, and the couples must be independent. Both hang on the same I2C
bus. Not built yet; the part limits are to be checked against the data sheets.

```
 fixture side          ‖ barrier ‖            isolated side

 5 V ──[ isolated DC/DC 5V→5V, 1 W ]── 5V_ISO ─┬─ 270R ── GND_ISO   (minimum load)
                                               ├─[ LDO 3.3 V ]── ISO1540 VCC1
                                               └─[ REF5030 ]──── 3V0 (MCP4725 VDD)

 SDA ── SDA2 [        ] SDA1 ──┬── MCP4725 SDA     10k pull-ups to 3V0
 SCL ── SCL2 [ISO1540 ] SCL1 ──┴── MCP4725 SCL
 3V3 ── VCC2 [        ] VCC1
 GND ── GND2             GND1 ── GND_ISO

 MCP4725 OUT ── R1 4.99k ──┬────────────[relay tc1_wire]──── TC1+
                           R2 100R ∥ 100 nF
                           └── GND_ISO
 3V0 ── R4 15k ──┬────────────────────────────────────────── TC1−
                 R3 10R
                 └── GND_ISO
```

* **GND_ISO never meets another ground.** The only link to the DUT is TC+ and TC−.
* The DC/DC (such as a B0505S-1W) is unregulated and rises without the minimum load.
* The MCP4725's supply is its reference: REF5030, not the LDO.
* ISO1540: side 2 to the STM32, side 1 to the MCP4725. Two side 1s must not share a bus.
* R1, R2 0.1 %, 25 ppm: gain 100 / 5090 = 0.01965, about 0.35 °C per step. R3, R4 raise TC− by 2 mV
  (`offset_mv` −2), for temperatures below the cold junction.
* Once, at the STM32: 2.2–4.7 kΩ pull-ups to 3.3 V on PB6 and PB7.
* A0 low is 96 (`dac1`), high is 97 (`dac2`). Some breakout boards start at 98: see `bus.scan`.
* Relays with a low thermal EMF: 40 µV is 1 °C.
* If readings jitter: 10 nF from GND_ISO to the DUT's ground.

A new MCP4725 starts at mid-scale, **about 680 °C**. Keep `tc1_wire` and `tc2_wire` open until the
board has booted; they are open when safe.

Commissioning:

1. Without the DUT: GND_ISO to the fixture's ground is open.
2. `bus.scan` finds 96 and 97.
3. Measure TC+ to TC− with a microvolt meter at 25 and 1200 °C; correct `gain` and `offset_mv`.
4. With the DUT: TC− is about 0.7 V above its ground. Near 0 V, something grounds the module.
5. Set `cold_junction_c` to what the MAX31856 reports, not to room temperature.

## Measurements

| Requirement | Stimulus | Response |
|---|---|---|
| HWR-01: coil released ≤ 1 s after `HEAT_EN` stops | edge `heat_en` `any`, `pick: last` | `heat_en_dc` `below_v` 0.8, or `coil_feedback` edge |
| SWR-NFR-04: heat off ≤ 500 ms, contactor ≤ 1 s | `relay.set` `tc1_wire` open | `ssr` `falling`; `heat_en` `quiet_ms` 350; `coil_permit` `falling` |
| Supervisor's own trip, one 100 ms cycle | `relay.set` `tc1_wire` open | `coil_permit` `falling` |
| Over temperature | `thermocouple.set` | `coil_permit` `falling`; `heat_en` `quiet_ms` |
| Lid: one safety cycle | `relay.set` `lid` open | `heat_en` `quiet_ms` 350 |
| Reset does not heat | `digital.set` `esp_en` low | `heat_en` `quiet_ms` 350; `edge.start` on `ssr` sees none |
| CLEAR only when held 500 ms | `digital.pulse` `sup_clear` low, 400 and 600 ms | `coil_permit` `rising` |

Notes:

* `HEAT_EN` toggles about every 100 ms, so `quiet_ms` must be well above that. The result is the last
  edge; heat is authorised one safety period longer at most.
* The stop of `HEAT_EN` is not the release of the coil: it decays with τ ≈ 155 ms. Measure both. To
  see it: `adc.capture` on `heat_en_dc`, 2000 samples.
* Opening a relay takes milliseconds that count against the DUT. The MAX31856 detects a broken wire
  only during its own test, and filters: expect a spread, and measure often.
* `heat_en` toggles only during a firing, which only the knob can start (`enc`, `enc_btn`).
* A thermocouple jump is not physical and may trip on rate of rise; use `thermocouple.ramp` for the
  limit itself.
* **`coil_feedback` looks inverted in the DUT.** It is the drain of the coil transistors through
  33k/10k, with the coil to 12 V: about 2.8 V when the coil is off and the lid shut, low when it is
  energised. The supervisor takes high as energised (`SUP_PERMIT_SENSE_ACTIVE_HIGH` 1) and latches
  "permit stuck" after 2 s of a high with the permit withdrawn. If so, a healthy board trips 2 s after
  the lid is shut. Test: `supply` on, `lid` closed, then `coil_feedback` with `coil_permit` low.
