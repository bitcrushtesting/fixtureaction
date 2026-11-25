import asyncio
import json
import sys
from pathlib import Path

import pytest
from mcp import Client, StdioServerParameters

from fixtureaction import FixtureClient
from fixtureaction.mcp_server import build_server

BENCH = Path(__file__).parent.parent / "examples/bench-config.json"
EXAMPLE = Path(__file__).parent.parent / "examples/fan-controller.json"


async def use(client, tool, **args):
    result = await client.call_tool(tool, args)
    text = result.content[0].text
    if result.is_error:
        return text
    return json.loads(text)


def test_agent_session(sim):
    async def run():
        server = build_server(sim.port, json.loads(EXAMPLE.read_text()))
        async with Client(server) as c:
            names = {t.name for t in (await c.list_tools()).tools}
            assert {"set_analog", "run_sequence", "all_safe"} <= names
            assert not any(w in n for n in names for w in ("profile", "lease", "config"))

            channels = await use(c, "list_channels")
            assert channels["profile"]["name"] == "fan-controller"
            assert any(x.get("alias") == "tacho" for x in channels["channels"])

            r = await use(c, "set_analog", channel="setpoint", volts=2)
            assert r == {"channel": "AOUT1", "alias": "setpoint", "volts": 2}
            assert "limit" in await use(c, "set_analog", channel="setpoint", volts=3)
            assert "not_found" in await use(c, "set_digital", channel="nope", level="low")
            await use(c, "start_waveform", channel="ntc", shape="sine", hz=5, min_v=1, max_v=2)
            await use(c, "set_digital", channel="enable", level="high")
            await use(c, "start_frequency", channel="tacho", hz=100)
            await use(c, "sweep_frequency", channel="tacho", from_hz=100, to_hz=200, duration_ms=5)
            await use(c, "start_quadrature", channel="encoder", hz=10, reverse=True)
            await use(c, "wait_for_events", timeout_s=1)
            r = await use(
                c,
                "run_sequence",
                steps=[
                    {"at_ms": 0, "method": "relay.set",
                     "params": {"channel": "supply", "closed": True}},
                    {"at_ms": 20, "method": "freq.stop", "params": {"channel": "tacho"}},
                ],
            )  # fmt: skip
            assert r == {"steps": 2, "duration_ms": 20}
            r = await use(c, "wait_for_events", timeout_s=2)
            assert r["events"][0]["params"]["ok"] is True
            state = {x["channel"]: x for x in (await use(c, "get_state"))["channels"]}
            assert state["RLY1"]["closed"] is True
            assert state["FREQ1"]["mode"] == "off"
            assert (await use(c, "all_safe")) == {"safe": True}
            await use(c, "set_relay", channel="supply", closed=True)
        # Closing the server leaves nothing on.
        with FixtureClient(sim.port) as f:
            state = {x["channel"]: x for x in f.call("system.state")["channels"]}
            assert state["RLY1"]["closed"] is False

    asyncio.run(run())


def test_starts_without_a_board_and_says_so(monkeypatch):
    async def run():
        async with Client(build_server("/dev/does-not-exist")) as c:
            assert "cannot open the fixture" in await use(c, "get_state")

    asyncio.run(run())


def test_reports_a_lost_board(sim):
    async def run():
        async with Client(build_server(sim.port)) as c:
            await use(c, "get_state")
            sim.kill()
            sim.wait()
            texts = [await use(c, "get_state") for _ in range(3)]
            assert all(isinstance(t, str) for t in texts)
            assert any("lost" in t for t in texts)

    asyncio.run(run())


@pytest.mark.parametrize("profile", [[], ["--profile", str(EXAMPLE)]])
def test_over_stdio(sim, profile):
    async def run():
        params = StdioServerParameters(
            command=sys.executable,
            args=["-m", "fixtureaction.mcp_server", "--port", sim.port, *profile],
        )
        async with Client(params) as c:
            r = await use(c, "set_relay", channel="RLY1", closed=True)
            assert r["closed"] is True

    asyncio.run(run())


def test_configuration(sim):
    async def run():
        bench = json.loads(BENCH.read_text())
        async with Client(build_server(sim.port, config=bench, allow_config=True)) as c:
            assert (await use(c, "get_configuration"))["config"] == bench
            assert (await use(c, "scan_bus", bus="I2C1"))["addresses"] == [0x60, 0x61, 0x62]
            r = await use(c, "set_thermocouple", channel="TC1", celsius=300, cold_junction_c=22)
            assert r["cold_junction_c"] == 22
            await use(c, "ramp_thermocouple", channel="TC1", to_c=310, duration_ms=50)
            assert (await use(c, "wait_for_events", timeout_s=2))["events"]
            bench["channels"] = bench["channels"][:1]
            assert (await use(c, "configure", config=bench))["channels"] == 1
            bench["channels"][0]["pin"] = "PA11"
            assert "reserved" in await use(c, "configure", config=bench)

    asyncio.run(run())


def test_measuring(sim):
    async def run():
        async with Client(build_server(sim.port)) as c:
            await use(c, "set_analog", channel="AOUT1", volts=1)
            assert abs((await use(c, "read_adc", channel="AIN1"))["volts"] - 1) < 0.001
            assert len((await use(c, "record_adc", channel="AIN1", count=50))["volts"]) == 50
            assert len((await use(c, "fetch_adc", channel="AIN1"))["volts"]) == 50
            await use(c, "set_digital", channel="DOUT1", level="low")
            await use(c, "start_edges", channel="IN1")
            r = await use(
                c,
                "measure_latency",
                stimulus={"method": "digital.set", "params": {"channel": "DOUT1", "level": "high"}},
                response={"channel": "IN1", "edge": "rising"},
                timeout_ms=500,
            )
            assert r["status"] == "done"
            await use(c, "stop_edges", channel="IN1")
            r = await use(c, "read_edges", channel="IN1", count=10)
            assert r["rising"] == 1
            assert r["edges"][0]["to"] == "high"
            r = await use(
                c,
                "measure_latency",
                stimulus={"channel": "IN1", "edge": "any"},
                response={"channel": "AIN1", "above_v": 0.5},
                timeout_ms=100,
            )
            assert "already there" in r

    asyncio.run(run())
