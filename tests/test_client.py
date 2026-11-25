import json
import os
import signal
import subprocess
import sys
import textwrap
import time
from pathlib import Path

import pytest

from fixtureaction import FixtureClient, FixtureError, FixtureLostError, RpcError
from fixtureaction.cli import main, parse_params

BENCH = Path(__file__).parent.parent / "examples/bench-config.json"
EXAMPLE = Path(__file__).parent.parent / "examples/fan-controller.json"


def test_call(fixture):
    assert fixture.call("system.identify")["serial"] == "SIM"
    assert fixture.call("freq.start", channel="FREQ1", hz=1000)["hz"] == 1000


def test_refusal_has_a_kind(fixture):
    with pytest.raises(RpcError) as e:
        fixture.call("analog.set", channel="AOUT1", volts=12)
    assert e.value.kind == "limit"
    assert "0 to 3.3 V" in str(e.value)


def test_nan_never_leaves_the_host(fixture):
    with pytest.raises(ValueError):
        fixture.call("analog.set", channel="AOUT1", volts=float("nan"))


def test_events(fixture):
    fixture.call("digital.pulse", channel="DOUT1", level="high", width_ms=30)
    (event,) = fixture.poll_events(2)
    assert event["method"] == "event.done"
    assert event["params"]["channel"] == "DOUT1"
    assert fixture.poll_events() == []


def test_full_sequence_fits_on_one_line(fixture):
    step = {
        "method": "analog.wave",
        "params": {
            "channel": "AOUT1", "shape": "triangle", "hz": 1234.5678,
            "min_v": 0.123456, "max_v": 3.123456,
        },
    }  # fmt: skip
    steps = [{"at_ms": 86_400_000 - 32 + i, **step} for i in range(32)]
    assert fixture.call("sequence.run", steps=steps)["steps"] == 32


def test_overlong_request_is_an_error_not_a_hang(fixture):
    with pytest.raises(RpcError, match="too long"):
        fixture.call("digital.set", channel="x" * 9000, level="low")
    assert fixture.call("system.ping")


def test_example_profile(fixture):
    profile = json.loads(EXAMPLE.read_text())
    assert fixture.call("profile.load", **profile)["locked"]
    assert fixture.call("profile.load", **profile)["locked"]
    time.sleep(0.03)  # relays count as closed until 20 ms after boot
    fixture.call("relay.set", channel="motor_fwd", closed=True)
    with pytest.raises(RpcError) as e:
        fixture.call("relay.set", channel="motor_rev", closed=True)
    assert e.value.kind == "interlock"


def test_board_goes_safe_when_the_host_process_dies(sim):
    code = textwrap.dedent("""
        import sys, time
        from fixtureaction import FixtureClient
        c = FixtureClient(sys.argv[1])
        c.hold_lease(500)
        c.call("relay.set", channel="RLY1", closed=True)
        print("ready", flush=True)
        time.sleep(60)
    """)
    host = subprocess.Popen(
        [sys.executable, "-c", code, sim.port], stdout=subprocess.PIPE, text=True
    )
    assert host.stdout.readline() == "ready\n"

    time.sleep(1.0)  # two leases long: the keepalive has to hold it
    os.kill(host.pid, signal.SIGKILL)
    host.wait()
    with FixtureClient(sim.port) as c:
        # Reading it right away proves the keepalive worked; this renews the lease.
        relays = {x["channel"]: x for x in c.call("system.state")["channels"]}
        assert relays["RLY1"]["closed"] is True
        time.sleep(0.8)
        state = c.call("system.state")
        assert state["last_safe_reason"] == "lease"
        assert not {x["channel"]: x for x in state["channels"]}["RLY1"]["closed"]


def test_losing_the_board(sim, fixture):
    fixture.call("system.ping")
    sim.kill()
    sim.wait()
    with pytest.raises(FixtureError):
        fixture.call("system.ping")
    with pytest.raises(FixtureLostError):
        fixture.call("system.ping")
    assert fixture.lost


def test_missing_port():
    with pytest.raises(FixtureError):
        FixtureClient("/dev/does-not-exist")


def test_parse_params():
    assert parse_params(["channel=FREQ1", "hz=10", "on=true"]) == {
        "channel": "FREQ1",
        "hz": 10,
        "on": True,
    }
    assert parse_params(['{"a": 1}']) == {"a": 1}
    with pytest.raises(ValueError):
        parse_params(["nonsense"])


def test_cli(sim, capsys):
    args = ["--port", sim.port]
    assert main([*args, "call", "relay.set", "channel=RLY2", "closed=true"]) == 0
    assert json.loads(capsys.readouterr().out) == {"channel": "RLY2", "closed": True}
    # Without a lease, outputs hold between two commands.
    assert main([*args, "state"]) == 0
    assert "RLY2   closed=True" in capsys.readouterr().out
    assert main([*args, "safe"]) == 0
    assert main([*args, "load", str(EXAMPLE)]) == 0
    assert main([*args, "methods"]) == 0
    assert main([*args, "call", "relay.set", "channel=RLY99", "closed=true"]) == 1
    assert "not_found" in capsys.readouterr().err


def test_cli_config(sim, capsys):
    args = ["--port", sim.port, "config"]
    assert main([*args, "load", str(BENCH), "--save"]) == 0
    assert json.loads(capsys.readouterr().out)["saved"] is True
    assert main([*args, "show"]) == 0
    assert json.loads(capsys.readouterr().out)["config"] == json.loads(BENCH.read_text())
    assert main([*args, "erase"]) == 0


def test_thermocouple_profile(fixture):
    fixture.call("config.load", config=json.loads(BENCH.read_text()))
    limits = {"TC1": {"alias": "kiln", "max": 500}}
    fixture.call("profile.load", name="p", channels=limits)
    assert fixture.call("thermocouple.set", channel="kiln", celsius=400)["celsius"] == 400
    with pytest.raises(RpcError, match="limit"):
        fixture.call("thermocouple.set", channel="kiln", celsius=600)


# The simulator has PC0 (DOUT1) wired to PC8 (IN1) and PA4 (AOUT1) to PA1 (AIN1).
def test_measure_latency(fixture):
    fixture.call("digital.set", channel="DOUT1", level="low")
    stimulus = {"method": "digital.set", "params": {"channel": "DOUT1", "level": "high"}}
    r = fixture.measure_latency(stimulus, {"channel": "IN1", "edge": "rising"}, 500)
    assert r["status"] == "done"
    assert r["latency_us"] < 5000
    r = fixture.measure_latency(stimulus, {"channel": "IN2", "edge": "rising"}, 100)
    assert r == {"status": "timeout", "detail": "no response"}


def test_capture_adc(fixture):
    fixture.call("analog.set", channel="AOUT1", volts=1.5)
    volts = fixture.capture_adc("AIN1", 300)
    assert len(volts) == 300
    assert volts[-1] == pytest.approx(1.5, abs=0.001)
    assert fixture.fetch_adc("AIN1") == volts
    fixture.call("adc.capture", channel="AIN1", count=2000, every_ms=1000)
    with pytest.raises(FixtureError, match="of 2000"):
        fixture.fetch_adc("AIN1")


SAFEKILN = Path(__file__).parent.parent / "examples/safekiln"


def test_safekiln_configuration_and_profile(fixture):
    config = json.loads((SAFEKILN / "config.json").read_text())
    assert fixture.call("config.load", config=config)["channels"] == len(config["channels"])
    fixture.call("profile.load", **json.loads((SAFEKILN / "profile.json").read_text()))
