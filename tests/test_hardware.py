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
        assert len(board.call("system.state")["channels"]) == 24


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
