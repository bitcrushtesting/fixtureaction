# Bring-up

Done on a NUCLEO-G0B1RE on 2026-11-25, over the ST-LINK: `tests/test_hardware.py`, and over SWD pin
levels (idle, duty 0 and 1, stopped, after a train), quadrature order in both directions, DAC output
codes, a saved configuration over a reset, and the watchdog during a provoked hang.

By its own ADC and edge capture (`monitor` channels): DAC voltages, sine RMS, frequencies from 5 Hz to
20 kHz, duty, counted trains, latency (its own: 6 µs at worst), a flood of edges. Every ADC pin, driven
over SWD one by one: the right channel, 3.295 V and 6 mV.

Still to do, without a DUT connected:

1. **Native USB**: enumerates, `fixtureaction ports` lists it, `state` 1000 times without an error.
   Unplug it (powered externally), and put the host to sleep: `event.safe` says `usb`.
2. **Reset state**: while holding reset, every relay driver input is off through its pull resistor.
3. **Analog**, with a meter: 0, 1.65 and 3.3 V on all outputs. The DAC buffer does not quite reach
   the rails. The Nucleo measured 3.23 V supply: set `vdd`. Waveforms at 0.1 Hz, 50 Hz and 5 kHz.
4. **Frequency**, with a counter: 1 Hz, 1 kHz and 1 MHz on all four. Trains of 1, 2 and 1000 pulses
   at 20 kHz, counted, all four at once under load. Sweeps without glitches.
5. **I2C**: `bus.scan` finds an MCP4725; output voltages; unplug it while running (`event.fault`)
   and plug it in again; pull it out in the middle of a byte (bus recovery).
6. **SPI**: MCP4822 and MCP4922 output voltages, both outputs, both gains.
7. **Thermocouple**: the EMF with a microvoltmeter, then the reading of a real thermocouple meter.
8. **Timing**: scope a 1 ms pulse and a 32 step sequence while polling `system.state`. Answering
   blocks the engine for as long as JSON takes on the M0+; measure the jitter.
