"""Runs on a real board with nothing connected to its outputs:

FIXTUREACTION_HW_PORT=/dev/cu.usbmodem1303 uv run pytest tests/test_hardware.py

Reads pins back, but cannot see edges: frequencies and waveforms need a scope.
Leaves the board with its built-in configuration.
"""

import json
import os
import time
from pathlib import Path

import pytest

from fixtureaction import FixtureClient, RpcError

PORT = os.environ.get("FIXTUREACTION_HW_PORT")
pytestmark = pytest.mark.skipif(not PORT, reason="FIXTUREACTION_HW_PORT is not set")

ROOT = Path(__file__).parent.parent
DEFAULT = json.loads((ROOT / "firmware/config/nucleo-default.json").read_text())


def events(board, seconds, count=1):
    """Waits for events other than event.safe, which every config.load causes."""
    found = []
    end = time.monotonic() + seconds
    while len(found) < count and time.monotonic() < end:
        found += [e["params"] for e in board.poll_events(0.1) if e["method"] != "event.safe"]
    return found


@pytest.fixture
def board():
    with FixtureClient(PORT) as client:
        client.call("system.lease", ms=0)
        client.call("config.load", config=DEFAULT)
        yield client
        client.call("config.load", config=DEFAULT)


def test_digital_readback(board):
    for i in range(1, 9):
        for level in ("low", "high", "low"):
            r = board.call("digital.set", channel=f"DOUT{i}", level=level)
            time.sleep(0.002)
            assert board.call("digital.read", channel=f"DOUT{i}")["pin"] == level, r


def test_pulse_duration(board):
    start = board.call("system.ping")["uptime_ms"]
    board.call("digital.pulse", channel="DOUT1", level="high", width_ms=250)
    (event,) = events(board, 2)
    assert 250 <= event["uptime_ms"] - start <= 280


@pytest.mark.parametrize("channel", ["FREQ1", "FREQ2", "FREQ3", "FREQ4"])
def test_counted_pulses_take_the_right_time(board, channel):
    """At 10 Hz, one pulse more or less would show."""
    for hz, pulses in ((10, 1), (10, 5), (20000, 10000)):
        start = board.call("system.ping")["uptime_ms"]
        board.call("freq.start", channel=channel, hz=hz, pulses=pulses)
        (event,) = events(board, 3)
        assert event["channel"] == channel
        ms = event["uptime_ms"] - start
        assert pulses / hz * 1000 - 2 <= ms <= pulses / hz * 1000 + 30


def test_four_fast_trains_under_load(board):
    for i in range(1, 5):
        board.call("freq.start", channel=f"FREQ{i}", hz=20000, pulses=40000)
    end = time.monotonic() + 3.0
    while time.monotonic() < end:
        board.call("system.state")
    done = [e["channel"] for e in events(board, 1, 4)]
    assert sorted(done) == ["FREQ1", "FREQ2", "FREQ3", "FREQ4"]


def test_sweep_and_quadrature(board):
    board.call("freq.sweep", channel="FREQ1", from_hz=100, to_hz=1000, duration_ms=500)
    assert events(board, 2)[0]["channel"] == "FREQ1"
    assert board.call("freq.quadrature", channel="FREQ2", hz=1000, reverse=True)["hz"] == 1000


def test_many_requests(board):
    for _ in range(1000):
        assert len(board.call("system.state")["channels"]) == 29


def test_long_lines_both_ways(board):
    step = {
        "method": "analog.wave",
        "params": {
            "channel": "AOUT1", "shape": "triangle", "hz": 1234.5678,
            "min_v": 0.123456, "max_v": 3.123456,
        },
    }  # fmt: skip
    steps = [{"at_ms": i, **step} for i in range(32)]
    assert board.call("sequence.run", steps=steps)["steps"] == 32
    (event,) = events(board, 3)
    assert event["ok"]
    with pytest.raises(RpcError, match="too long"):
        board.call("digital.set", channel="x" * 9000, level="low")
    assert board.call("system.ping")


def test_lease(board):
    board.call("digital.set", channel="DOUT1", level="high")
    board.call("system.lease", ms=500)
    time.sleep(0.8)
    state = board.call("system.state")
    assert state["last_safe_reason"] == "lease"
    assert state["channels"][0]["level"] == "z"


def test_every_gpio_can_be_driven(board):
    """Finds pins that the Nucleo holds, and mistakes in the pin tables."""
    pins = board.call("config.capabilities")["digital_and_relay"]
    stuck = []
    for at in range(0, len(pins), 32):
        group = pins[at : at + 32]
        channels = [{"id": p, "type": "digital", "pin": p} for p in group]
        board.call("config.load", config={"name": "gpio", "channels": channels})
        for p in group:
            for level in ("high", "low"):
                board.call("digital.set", channel=p, level=level)
                if board.call("digital.read", channel=p)["pin"] != level:
                    stuck.append((p, level))
            board.call("digital.set", channel=p, level="z")
    assert stuck == []


def test_missing_i2c_device_is_reported(board):
    config = {
        "name": "i2c",
        "buses": [{"id": "I2C1", "scl": "PB6", "sda": "PB7"}],
        # 0x67 is unlikely to be there
        "devices": [{"id": "dac", "type": "mcp4725", "bus": "I2C1", "address": 0x67}],
        "channels": [{"id": "A", "type": "analog", "device": "dac"}],
    }
    r = board.call("config.load", config=config)
    assert r["devices"] == [{"id": "dac", "present": False}]
    with pytest.raises(RpcError) as e:
        board.call("analog.set", channel="A", volts=1)
    assert e.value.kind == "hardware"
    board.call("bus.scan", bus="I2C1")


def test_thermocouple_on_the_internal_dac(board):
    config = {
        "name": "tc",
        "channels": [
            {"id": "TC1", "type": "thermocouple", "pin": "PA4", "couple": "K", "gain": 0.02}
        ],
    }
    board.call("config.load", config=config)
    r = board.call("thermocouple.set", channel="TC1", celsius=500)
    assert r["emf_mv"] == pytest.approx(20.644 - 1.0, abs=0.02)
    board.call("thermocouple.ramp", channel="TC1", to_c=600, duration_ms=300)
    (event,) = events(board, 2)
    assert event["channel"] == "TC1"


def test_save_and_erase_config(board):
    if board.call("config.get")["source"] == "stored":
        pytest.skip("a saved configuration is in use")
    small = {"name": "saved", "channels": [{"id": "D", "type": "digital", "pin": "PC0"}]}
    assert board.call("config.load", config=small, save=True)["saved"]
    # Long enough to need several flash pages.
    big = {
        "name": "big",
        "channels": [
            {"id": f"D{i}", "type": "digital", "pin": p, "description": "x" * 120}
            for i, p in enumerate(board.call("config.capabilities")["digital_and_relay"][:30])
        ],
    }
    assert board.call("config.load", config=big, save=True)["saved"]
    assert board.call("config.erase")["erased"]


# Monitors see the fixture's own outputs, so these need no wires.
LOOP = {
    "name": "loop",
    "channels": [
        {"id": "D", "type": "digital", "pin": "PC0"},
        {"id": "D_IN", "type": "input", "monitor": "D"},
        {"id": "F", "type": "freq", "pin": "PB9"},
        {"id": "F_IN", "type": "input", "monitor": "F"},
        {"id": "Q", "type": "freq", "pin": "PA6", "pin_b": "PA7"},
        {"id": "Q_IN", "type": "input", "monitor": "Q"},
        {"id": "A", "type": "analog", "pin": "PA4"},
        {"id": "A_IN", "type": "adc", "monitor": "A"},
        {"id": "B", "type": "analog", "pin": "PA5"},
        {"id": "B_IN", "type": "adc", "monitor": "B"},
        {"id": "X_IN", "type": "adc", "pin": "PB10"},
        {"id": "R", "type": "relay", "pin": "PB1"},
        {"id": "R_IN", "type": "input", "monitor": "R"},
    ],
}


@pytest.fixture
def loop(board):
    board.call("config.load", config=LOOP)
    time.sleep(0.05)
    return board


def latency(board, stimulus, response, timeout_ms=2000):
    return board.measure_latency(stimulus, response, timeout_ms)


def test_adc_follows_dac(loop):
    for channel in ("A", "B"):
        for volts in (0.2, 0.5, 1.0, 1.65, 2.5, 3.0):
            actual = loop.call("analog.set", channel=channel, volts=volts)["volts"]
            time.sleep(0.005)
            r = loop.call("adc.read", channel=f"{channel}_IN")
            # The output is relative to vdd, configured as 3.3 V; the Nucleo has 3.23 V.
            assert r["volts"] == pytest.approx(actual, rel=0.04, abs=0.01), r
            assert r["ac_rms_v"] < 0.005


def test_adc_sees_a_waveform(loop):
    loop.call("analog.wave", channel="A", shape="sine", hz=50, min_v=0.65, max_v=2.65)
    time.sleep(0.05)
    r = loop.call("adc.read", channel="A_IN", ms=100)
    assert r["samples"] == 100
    assert r["ac_rms_v"] == pytest.approx(2**-0.5, rel=0.05)
    assert r["volts"] == pytest.approx(1.65, rel=0.05)


def test_adc_capture(loop):
    loop.call("adc.capture", channel="A_IN", count=200)
    loop.call(
        "sequence.run",
        steps=[{"at_ms": 100, "method": "analog.set", "params": {"channel": "A", "volts": 2}}],
    )
    assert len(events(loop, 2, 2)) == 2
    volts = loop.call("adc.fetch", channel="A_IN")["volts"]
    assert len(volts) == 200
    step = next(i for i, v in enumerate(volts) if v > 1)
    assert 100 <= step <= 130  # plus the time between the two requests
    assert max(volts[: step - 1]) < 0.1
    assert min(volts[step + 2 :]) > 1.9


@pytest.mark.parametrize("channel", ["F", "Q"])
@pytest.mark.parametrize("hz", [5, 50, 1000, 20000])
def test_measured_frequency(loop, channel, hz):
    loop.call("freq.start", channel=channel, hz=hz, duty=0.25)
    time.sleep(0.1)
    loop.call("edge.start", channel=f"{channel}_IN", duration_ms=1000)
    assert len(events(loop, 3)) == 1
    r = loop.call("edge.read", channel=f"{channel}_IN")
    assert "flooded" not in r
    assert r["hz"] == pytest.approx(hz, rel=1e-3)
    assert r["duty"] == pytest.approx(0.25, abs=0.0002 + hz * 5e-6)


def test_counted_trains_are_seen_exactly(loop):
    for pulses in (1, 2, 1000, 20000):
        loop.call("edge.start", channel="F_IN")
        loop.call("freq.start", channel="F", hz=10000, pulses=pulses)
        events(loop, 5)
        loop.call("edge.stop", channel="F_IN")
        r = loop.call("edge.read", channel="F_IN")
        assert (r["rising"], r["falling"]) == (pulses, pulses)


def test_flood_does_not_stop_the_board(loop):
    loop.call("edge.start", channel="F_IN")
    loop.call("freq.start", channel="F", hz=1_000_000)
    time.sleep(0.2)
    r = loop.call("edge.read", channel="F_IN")
    assert r["flooded"] and not r["capturing"]
    for _ in range(50):
        loop.call("system.state")


def test_own_latency_is_microseconds(loop):
    worst = 0
    for i in range(200):
        level = "high" if i % 2 == 0 else "low"
        r = latency(
            loop,
            {"method": "digital.set", "params": {"channel": "D", "level": level}},
            {"channel": "D_IN", "edge": "any"},
        )
        assert r["status"] == "done", r
        worst = max(worst, r["latency_us"])
    print("worst", worst, "us")
    assert worst < 50
    r = latency(
        loop,
        {"method": "relay.set", "params": {"channel": "R", "closed": True}},
        {"channel": "R_IN", "edge": "rising"},
    )
    assert r["latency_us"] < 100


def test_latency_of_a_known_delay(loop):
    """A pulse of 100 ms, measured edge to edge on its own channel."""
    loop.call(
        "measure.latency",
        stimulus={"channel": "D_IN", "edge": "rising"},
        response={"channel": "D_IN", "edge": "falling"},
        timeout_ms=2000,
    )
    loop.call("digital.set", channel="D", level="low")
    loop.call("digital.pulse", channel="D", level="high", width_ms=100)
    time.sleep(0.2)
    r = loop.call("measure.result")
    assert r["latency_us"] == pytest.approx(100_000, abs=2000), r


def test_latency_analog_response(loop):
    r = latency(
        loop,
        {"method": "analog.set", "params": {"channel": "A", "volts": 2}},
        {"channel": "A_IN", "above_v": 1},
    )
    assert r["latency_us"] <= 2000, r


def test_latency_until_quiet(loop):
    loop.call("freq.start", channel="F", hz=20)
    r = latency(
        loop,
        {"method": "freq.stop", "params": {"channel": "F"}},
        {"channel": "F_IN", "quiet_ms": 200},
    )
    assert r["status"] == "done"
    assert r["latency_us"] <= 100


def test_memory_holds_out(board):
    """Everything that takes memory at once. A board out of memory resets."""
    adc = ["PA0", "PA1", "PA4", "PA5", "PA6", "PA7", "PB0", "PB1"]
    inputs = [f"PC{i}" for i in range(9)] + [f"PB{i}" for i in (10, 11, 12, 13, 14, 15)]
    channels = [
        {"id": "F", "type": "freq", "pin": "PB9"},
        {"id": "F_IN", "type": "input", "monitor": "F"},
        *({"id": p, "type": "input", "pin": p, "pull": "down"} for p in inputs),
        *({"id": p, "type": "adc", "pin": p} for p in adc),
        *({"id": f"D{i}", "type": "digital", "pin": f"PD{i}"} for i in range(7)),
    ]
    for c in channels:
        c["description"] = "x" * 110
    config = {"name": "mem", "channels": channels}
    board.call("config.load", config=config)
    start = board.call("system.ping")["uptime_ms"]
    for p in [*inputs, "F_IN"]:
        board.call("edge.start", channel=p)
    board.call("freq.start", channel="F", hz=1000)
    for p in adc:
        board.call("adc.capture", channel=p, count=250)
    step = {"method": "edge.start", "params": {"channel": "PC0", "duration_ms": 86_400_000}}
    steps = [{"at_ms": i, **step} for i in range(32)]
    board.call("sequence.run", steps=steps, repeat=1000, period_ms=100)
    for _ in range(3):
        for method in ("config.get", "system.state", "system.channels", "rpc.methods"):
            board.call(method)
        for p in adc:
            board.call("adc.fetch", channel=p)
        with pytest.raises(RpcError, match="no channel"):
            board.call("digital.set", channel="x" * 8000, level="low")
    board.call("config.load", config=config)
    aliases = {c["id"]: {"alias": "a" * 20 + c["id"], "description": "y" * 120} for c in channels}
    board.call("profile.load", name="p", channels=dict(list(aliases.items())[:30]))
    assert board.call("system.ping")["uptime_ms"] > start
