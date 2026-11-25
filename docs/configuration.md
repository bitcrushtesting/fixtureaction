# Configuration

Says what the hardware is: which pin does what, and which chips hang on the SPI and I2C buses.
(What an agent may do with it is the [profile](../README.md#profiles).) One JSON format, three ways:

* **API**: `config.load`, or `fixtureaction config load bench.json`. With `save` (`--save`) it is
  kept in flash and used at every boot. `config.erase` goes back to the built-in one at the next
  reset.
* **MCP**: `fixtureaction-mcp --config bench.json`. With `--allow-config` the agent can configure.
* **Build**: `cmake --preset target -DFIXA_CONFIG=/path/to/bench.json` makes it the built-in one.

Loading goes safe, releases all pins, and drops the profile. It is refused while a profile is
locked. A configuration with any error changes nothing. If a saved one no longer fits the firmware,
the built-in one is used and `system.identify` says why.

Examples: [nucleo-default.json](../firmware/config/nucleo-default.json) (built in),
[bench-config.json](../examples/bench-config.json) (with external DACs).

## Top level

`name`, `vdd` (default 3.3; measure it, it is the reference of the on-chip outputs), `buses`,
`devices`, `channels` (up to 32).

## Buses

| `id` | Pins |
|---|---|
| `I2C1` | `scl` PB6, `sda` PB7, or PB8, PB9 |
| `I2C2` | `scl` PB10, `sda` PB11, or PB13, PB14 |
| `SPI1` | `sck` PB3, `mosi` PB5, or PA5, PA7 |
| `SPI2` | `sck` PB13, `mosi` PB15 |

`hz`: I2C 100000 or 400000 (default), SPI 250000 to 16000000 (default 4000000; the next lower
possible one is used). I2C needs external pull-ups. SPI is mode 0 and write-only.

## Devices

| `type` | |
|---|---|
| `mcp4725` | I2C, `address` 96–103 (0x60–0x67), `vref` = its supply (default `vdd`) |
| `mcp4822` | SPI, `cs` pin, 2 outputs, internal 2.048 V, `gain` 1 or 2 |
| `mcp4922` | SPI, `cs` pin, 2 outputs, `vref`, `gain` 1 or 2 |

`config.load` and `config.get` report which I2C devices answer; SPI devices cannot. A DAC that stops
answering gives the error `hardware` and an `event.fault`, and is retried until it is safe.

An MCP4725 starts from its own EEPROM, at **mid-scale** when new, until the firmware sets it to its
safe value. The firmware never writes that EEPROM.

## Channels

All have `id`, `type` and optionally `description`.

| `type` | |
|---|---|
| `digital` | `pin`, `drive`: `push_pull` (default) or `open_drain` |
| `relay` | `pin`, `active`: `high` (default) or `low` |
| `analog` | `pin` (PA4, PA5: DAC; PA8, PA9: PWM) or `device` and `output` |
| | `min`, `max`: volts at the DUT for zero and full scale, if there is an amplifier |
| `freq` | `pin`: PA0, PA6, PB8 or PB9; `pin_b`: PA7, for quadrature with PA6 |
| `thermocouple` | see below |
| `adc` | `pin`, or `monitor`; `gain`, `offset_v`: volts at the DUT = gain × volts at the pin + offset |
| `input` | `pin`, or `monitor`; `pull`: `none` (default), `up`, `down` |

Digital and relay pins: PA0, PA1, PA4–PA10, PA15, PB0–PB15, PC0–PC12, PD0–PD6, PD8, PD9.
The rest is reserved for USB, SWD, the ST-LINK, the crystal and the Nucleo's button.

ADC pins: PA0, PA1, PA4–PA7, PB0–PB2, PB10–PB12, PC4, PC5; sources up to some 10 kΩ, 0 to 3.3 V, no
more. All are sampled 1000 times a second, each time for about 46 µs. Voltages are relative to the
chip's factory calibrated reference, not to `vdd`. Faster signals alias.

Inputs can be any digital pin, but each pin number once: PC3 and PB3 exclude each other.

`monitor` names a channel defined before and looks at its pin: an `input` at a `digital`, `relay` or
`freq` channel, an `adc` at an `analog` or `thermocouple` channel on PA4 or PA5. With it the fixture
tests itself, and sees who else drives an open drain line.

## Thermocouples

Types B (from 50 °C), E, J, K, N, R, S and T, after ITS-90. A thermocouple puts out microvolts per
degree, so the output of a DAC goes through a divider:

```
DAC ──R1──┬── DUT TC+        gain = R2 / (R1 + R2)
          R2                 offset_mv: what the DUT gets at 0 V out
          └── DUT TC−
```

* `pin` or `device` and `output`: the DAC.
* `couple`: the type.
* `gain`, `offset_mv`: the circuit. A negative offset (a bias) is needed for temperatures below the
  cold junction.
* `cold_junction_c` (default 25): the temperature at the DUT's terminals, which it adds back.
* `safe_c`: the safe state. The default is the cold junction, 0 mV. **A DUT that heats sees a cold
  sensor then**; choose what is safe for yours.

The channel's range in `system.channels` is what the circuit can reach. With a 12 bit DAC, a gain
that just covers the range gives about 0.3 °C per step for type K over its full range; less range,
finer steps. Measure `gain` and `offset_mv` with a meter: resistor tolerance is the main error.
Break detection can be tested with a relay in series. The divider's resistance (some 10 Ω for R2) is
in the path of the DUT's break detection current.

Many front ends bias the couple, the MAX31856 to about 0.7 V on T−. **The simulator must float
there**: an isolated supply and an I2C isolator for the DAC. A grounded divider pulls the bias down.
A circuit: [safekiln.md](safekiln.md#thermocouple-modules).
