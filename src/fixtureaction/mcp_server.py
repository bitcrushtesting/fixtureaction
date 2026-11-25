"""MCP server: gives AI agents the fixture as tools.

The human decides what the agent may do, by starting the server with a
configuration and a profile. Profiles and the raw JSON-RPC interface are
deliberately not tools; configuring the hardware is one only with --allow-config.
"""

from __future__ import annotations

import argparse
import json
import threading
from collections.abc import AsyncIterator
from contextlib import asynccontextmanager
from pathlib import Path
from typing import Annotated, Any, Literal

from mcp.server import MCPServer
from mcp.server.mcpserver.exceptions import ToolError
from mcp.types import ToolAnnotations
from pydantic import BaseModel, Field

from .client import FixtureClient, FixtureError, FixtureLostError

INSTRUCTIONS = """\
Controls a test fixture that drives the inputs of a real device under test (DUT).
Kinds adc and input observe the DUT; all others are outputs that feed it.

- Call list_channels first. Use channel ids (AOUT1) or aliases. Aliases and
  descriptions say what a channel is wired to; do not guess the wiring.
- Values outside the permitted range are refused, not clamped. A refusal is a
  decision by the person who set up the fixture: report it, do not work around it.
- The result of each tool is the state the output really has, for example the
  frequency after rounding to what the timer can make.
- Outputs hold until changed. Call all_safe when a test is finished or anything
  looks wrong. Outputs also go safe by themselves if the connection drops; then
  set up the test again.
- Thermocouple channels take the temperature the DUT should read. It is only right
  if cold_junction_c is the real temperature at the DUT's terminals.
- An error "hardware" means an external DAC does not answer: its output is unknown.
- Separate tool calls are not time-critical. If timing matters, use
  run_sequence (1 ms resolution, on the board) or the pulse and frequency tools.
- To time the DUT's reaction use measure_latency, never two tool calls. A relay's
  latency counts from its coil, so it includes the relay; to exclude it, use an edge
  on an input as the stimulus. Times are accurate to about 1 %, analog ones to 1 ms.
- An input result with "flooded" is void: the signal was too fast to count.
- A measurement that times out is a result too: report it as no response.
- A digital result has "level" (requested) and "pin" (measured). If they differ
  while driving low or high, something else is fighting the pin: release it.
"""

Channel = Annotated[str, Field(description="Channel id such as DOUT1, or its alias")]
Level = Literal["low", "high", "z"]

READ = ToolAnnotations(read_only_hint=True)
ACT = ToolAnnotations(read_only_hint=False, destructive_hint=True, open_world_hint=True)


class SequenceStep(BaseModel):
    at_ms: int = Field(ge=0, description="Time from the start of the sequence")
    method: Literal[
        "digital.set",
        "digital.pulse",
        "relay.set",
        "analog.set",
        "analog.wave",
        "freq.start",
        "freq.sweep",
        "freq.quadrature",
        "freq.stop",
        "thermocouple.set",
        "thermocouple.ramp",
        "adc.capture",
        "edge.start",
        "edge.stop",
    ]
    params: dict[str, Any] = Field(
        description="As for the matching tool: digital.set {channel, level}; digital.pulse "
        "{channel, level, width_ms, count?, period_ms?}; relay.set {channel, closed}; "
        "analog.set {channel, volts}; analog.wave {channel, shape, hz, min_v, max_v}; "
        "freq.start {channel, hz, duty?, pulses?}; freq.sweep {channel, from_hz, to_hz, "
        "duration_ms, duty?}; freq.quadrature {channel, hz, reverse?}; freq.stop {channel}; thermocouple.set "
        "{channel, celsius, cold_junction_c?}; thermocouple.ramp {channel, to_c, duration_ms}; "
        "adc.capture {channel, count, every_ms?}; edge.start {channel, duration_ms?}; "
        "edge.stop {channel}"
    )


class Stimulus(BaseModel):
    method: str | None = Field(None, description="A step method such as digital.set, run now")
    params: dict[str, Any] | None = Field(None, description="Of the method")
    channel: str | None = Field(None, description="Instead of a method: an input channel")
    edge: Literal["rising", "falling", "any"] | None = None
    pick: Literal["first", "last"] | None = Field(
        None, description="first edge (default), or the last one before the response"
    )


class Response(BaseModel):
    """A channel and exactly one condition."""

    channel: str
    edge: Literal["rising", "falling", "any"] | None = Field(None, description="input channel")
    quiet_ms: int | None = Field(
        None,
        description="input channel: stopped toggling, no edge for this long. Counts from its last "
        "edge. Choose several periods of the signal",
    )
    above_v: float | None = Field(None, description="adc channel")
    below_v: float | None = Field(None, description="adc channel")


class Session:
    """Connects on first use, so the server also starts without the fixture."""

    def __init__(
        self,
        port: str | None,
        profile: dict[str, Any] | None,
        config: dict[str, Any] | None,
    ):
        self._port = port
        self._config = config
        self._profile = profile
        self._client: FixtureClient | None = None
        self._lock = threading.Lock()

    def client(self) -> FixtureClient:
        with self._lock:
            if self._client and self._client.lost:
                # Say so once: the agent must know that its setup is gone.
                self._client.close()
                self._client = None
                raise FixtureLostError(
                    "the connection to the fixture was lost and its outputs went safe; "
                    "the next call reconnects, then set up the test again"
                )
            if self._client is None:
                client = FixtureClient(self._port)
                try:
                    # An earlier session may have left outputs on.
                    client.call("system.safe")
                    if self._config:
                        client.call("config.load", config=self._config)
                    if self._profile:
                        client.call("profile.load", **self._profile)
                    client.hold_lease()
                    client.poll_events()
                except FixtureError:
                    client.close()
                    raise
                self._client = client
            return self._client

    def call(self, method: str, **params: Any) -> Any:
        try:
            return self.client().call(method, **params)
        # ValueError: JSON has no NaN or infinity.
        except (FixtureError, ValueError) as e:
            raise ToolError(str(e)) from e

    def run(self, use: Any) -> Any:
        """For more than one call; `use` gets the client."""
        try:
            return use(self.client())
        except (FixtureError, ValueError) as e:
            raise ToolError(str(e)) from e

    def events(self, wait_s: float) -> list[dict[str, Any]]:
        try:
            return self.client().poll_events(wait_s)
        except FixtureError as e:
            raise ToolError(str(e)) from e

    def close(self) -> None:
        if self._client:
            try:
                self._client.call("system.safe")
                self._client.call("system.lease", ms=0)
            except FixtureError:
                pass  # the lease takes care of it
            self._client.close()
            self._client = None


def build_server(
    port: str | None = None,
    profile: dict[str, Any] | None = None,
    config: dict[str, Any] | None = None,
    allow_config: bool = False,
) -> MCPServer:
    session = Session(port, profile, config)

    @asynccontextmanager
    async def lifespan(_: MCPServer) -> AsyncIterator[None]:
        try:
            yield
        finally:
            session.close()

    mcp = MCPServer("fixtureaction", instructions=INSTRUCTIONS, lifespan=lifespan)

    @mcp.tool(annotations=READ)
    def list_channels() -> dict[str, Any]:
        """All channels with kind, alias, description and permitted range (V, Hz or C)."""
        return {
            "fixture": session.call("system.identify"),
            "profile": session.call("profile.get"),
            **session.call("system.channels"),
        }

    @mcp.tool(annotations=READ)
    def get_state() -> dict[str, Any]:
        """What every output is doing now, and why the fixture last went safe."""
        return session.call("system.state")

    @mcp.tool(annotations=ToolAnnotations(destructive_hint=False, idempotent_hint=True))
    def all_safe() -> dict[str, Any]:
        """Stops everything: relays open, analog 0 V, frequencies off, digital and
        thermocouples at their safe value."""
        return session.call("system.safe")

    @mcp.tool(annotations=ACT)
    def set_digital(channel: Channel, level: Level) -> dict[str, Any]:
        """Drives a digital output low or high, or releases it (z, high impedance)."""
        return session.call("digital.set", channel=channel, level=level)

    @mcp.tool(annotations=ACT)
    def pulse_digital(
        channel: Channel,
        level: Level,
        width_ms: int,
        count: int = 1,
        period_ms: int | None = None,
    ) -> dict[str, Any]:
        """Pulses a digital output (button press, reset), then restores its previous level.

        Returns at once; event.done reports the end. For count > 1 give period_ms, the
        time from one pulse's start to the next. For faster pulses use start_frequency.
        """
        return session.call(
            "digital.pulse",
            channel=channel,
            level=level,
            width_ms=width_ms,
            count=count,
            period_ms=period_ms,
        )

    @mcp.tool(annotations=READ)
    def read_digital(channel: Channel) -> dict[str, Any]:
        """The level measured on the pin of a digital or input channel."""
        return session.call("digital.read", channel=channel)

    @mcp.tool(annotations=ACT)
    def set_relay(channel: Channel, closed: bool) -> dict[str, Any]:
        """Closes or opens a relay. Interlocked relays cannot be closed together."""
        return session.call("relay.set", channel=channel, closed=closed)

    @mcp.tool(annotations=ACT)
    def set_analog(channel: Channel, volts: float) -> dict[str, Any]:
        """Puts a constant voltage on an analog channel. Ends a running waveform."""
        return session.call("analog.set", channel=channel, volts=volts)

    @mcp.tool(annotations=ACT)
    def start_waveform(
        channel: Channel,
        shape: Literal["sine", "triangle", "square", "saw"],
        hz: float,
        min_v: float,
        max_v: float,
    ) -> dict[str, Any]:
        """Plays a periodic waveform between two voltages (0.1 to 5000 Hz)."""
        return session.call(
            "analog.wave", channel=channel, shape=shape, hz=hz, min_v=min_v, max_v=max_v
        )

    @mcp.tool(annotations=ACT)
    def start_frequency(
        channel: Channel, hz: float, duty: float = 0.5, pulses: int = 0
    ) -> dict[str, Any]:
        """Square wave, for example a tacho or flow sensor. duty is 0 to 1.

        pulses = 0 runs until stopped. Otherwise exactly that many pulses are sent (up to
        20 kHz) and event.done reports the end.
        """
        return session.call("freq.start", channel=channel, hz=hz, duty=duty, pulses=pulses)

    @mcp.tool(annotations=ACT)
    def sweep_frequency(
        channel: Channel, from_hz: float, to_hz: float, duration_ms: int, duty: float = 0.5
    ) -> dict[str, Any]:
        """Sweeps a frequency linearly, then stays at to_hz. event.done reports the end."""
        return session.call(
            "freq.sweep",
            channel=channel,
            from_hz=from_hz,
            to_hz=to_hz,
            duration_ms=duration_ms,
            duty=duty,
        )

    @mcp.tool(annotations=ACT)
    def start_quadrature(channel: Channel, hz: float, reverse: bool = False) -> dict[str, Any]:
        """Simulates an incremental encoder (A and B, 90 degrees apart). hz is per channel."""
        return session.call("freq.quadrature", channel=channel, hz=hz, reverse=reverse)

    @mcp.tool(annotations=ACT)
    def stop_frequency(channel: Channel) -> dict[str, Any]:
        """Stops a frequency, sweep, pulse train or encoder; the output goes low."""
        return session.call("freq.stop", channel=channel)

    @mcp.tool(annotations=ACT)
    def set_thermocouple(
        channel: Channel, celsius: float, cold_junction_c: float | None = None
    ) -> dict[str, Any]:
        """Simulates a thermocouple whose hot end is at the given temperature.

        cold_junction_c is the temperature at the DUT's terminals; it stays in effect.
        The result has the voltage that is really put out (emf_mv).
        """
        return session.call(
            "thermocouple.set", channel=channel, celsius=celsius, cold_junction_c=cold_junction_c
        )

    @mcp.tool(annotations=ACT)
    def ramp_thermocouple(channel: Channel, to_c: float, duration_ms: int) -> dict[str, Any]:
        """Ramps a simulated thermocouple from where it is, then stays. event.done at the end."""
        return session.call(
            "thermocouple.ramp", channel=channel, to_c=to_c, duration_ms=duration_ms
        )

    @mcp.tool(annotations=READ)
    def read_adc(channel: Channel, ms: Annotated[int, Field(ge=1, le=100)] = 20) -> dict[str, Any]:
        """Measures a voltage of the DUT over the next ms: mean, extremes, RMS."""
        return session.call("adc.read", channel=channel, ms=ms)

    @mcp.tool(annotations=READ)
    def record_adc(
        channel: Channel,
        count: Annotated[int, Field(ge=1, le=2000)],
        every_ms: Annotated[int, Field(ge=1)] = 1,
    ) -> dict[str, Any]:
        """Records a voltage over time, up to 20 s, and returns the samples.

        To record what a stimulus does, put adc.capture into run_sequence before it, then
        call fetch_adc.
        """
        if count * every_ms > 20_000:
            raise ToolError("longer than 20 s: start adc.capture in a sequence, then fetch_adc")
        return {
            "every_ms": every_ms,
            "volts": session.run(lambda c: c.capture_adc(channel, count, every_ms)),
        }

    @mcp.tool(annotations=READ)
    def fetch_adc(channel: Channel) -> dict[str, Any]:
        """The samples of an adc.capture that a sequence started, once it is complete."""
        return {"volts": session.run(lambda c: c.fetch_adc(channel))}

    @mcp.tool(annotations=READ)
    def start_edges(channel: Channel, duration_ms: int | None = None) -> dict[str, Any]:
        """Starts counting and timing the edges of an input, for duration_ms or until stopped."""
        return session.call("edge.start", channel=channel, duration_ms=duration_ms)

    @mcp.tool(annotations=READ)
    def stop_edges(channel: Channel) -> dict[str, Any]:
        """Stops counting. The result stays for read_edges."""
        return session.call("edge.stop", channel=channel)

    @mcp.tool(annotations=READ)
    def read_edges(
        channel: Channel,
        offset: int = 0,
        count: Annotated[int, Field(ge=0, le=64)] = 0,
    ) -> dict[str, Any]:
        """Edge counts, frequency, duty and pulse widths since start_edges.

        With count also that many of the first 128 edges, timed from the start.
        """
        return session.call("edge.read", channel=channel, offset=offset, count=count)

    @mcp.tool(annotations=ACT)
    def measure_latency(
        stimulus: Stimulus,
        response: Response,
        timeout_ms: Annotated[int, Field(ge=1, le=60_000)],
    ) -> dict[str, Any]:
        """Times how long the DUT takes from a stimulus to its response, in microseconds.

        Waits for the result. status is done, timeout (with the reason) or aborted. With a
        quiet_ms response, the stimulus is applied only after the signal was seen toggling.
        above_v and below_v are refused if the voltage is there already.
        """
        return session.run(
            lambda c: c.measure_latency(
                stimulus.model_dump(exclude_none=True),
                response.model_dump(exclude_none=True),
                timeout_ms,
            )
        )

    @mcp.tool(annotations=ACT)
    def run_sequence(
        steps: Annotated[list[SequenceStep], Field(min_length=1, max_length=32)],
        repeat: int = 1,
        period_ms: int | None = None,
    ) -> dict[str, Any]:
        """Runs up to 32 timed steps on the board with 1 ms resolution.

        All steps are checked before the first one runs. Returns at once; event.sequence
        reports the end. If a step fails while running, everything goes safe. repeat > 1
        needs period_ms, the time from one round's start to the next.
        """
        return session.call(
            "sequence.run",
            steps=[s.model_dump() for s in steps],
            repeat=repeat,
            period_ms=period_ms,
        )

    @mcp.tool(annotations=READ)
    def get_sequence_status() -> dict[str, Any]:
        """Whether a sequence is running, and where it is."""
        return session.call("sequence.status")

    @mcp.tool(annotations=ACT)
    def abort_sequence() -> dict[str, Any]:
        """Stops the running sequence. Outputs stay as they are; see all_safe."""
        return session.call("sequence.abort")

    @mcp.tool(annotations=READ)
    def wait_for_events(
        timeout_s: Annotated[float, Field(ge=0, le=60)] = 0,
    ) -> dict[str, Any]:
        """Events since the last call (done, sequence, measure, safe). Waits for one if there is none."""
        return {"events": session.events(timeout_s)}

    if allow_config:

        @mcp.tool(annotations=READ)
        def get_configuration() -> dict[str, Any]:
            """The active pin, bus and device configuration, and what each pin can do."""
            return {
                **session.call("config.get"),
                "capabilities": session.call("config.capabilities"),
            }

        @mcp.tool(annotations=READ)
        def scan_bus(bus: Literal["I2C1", "I2C2"]) -> dict[str, Any]:
            """Addresses that answer on a configured I2C bus."""
            return session.call("bus.scan", bus=bus)

        @mcp.tool(annotations=ACT)
        def configure(config: dict[str, Any], save: bool = False) -> dict[str, Any]:
            """Replaces the pin, bus, device and channel configuration; all outputs go safe.

            The wiring is a fact about the bench: configure only what the user told you is
            connected. Get the current one first; its format is the one to send. Drops the
            profile. save keeps it over a power cycle.
            """
            return session.call("config.load", config=config, save=save)

    return mcp


def main() -> None:
    parser = argparse.ArgumentParser(prog="fixtureaction-mcp", description=__doc__)
    parser.add_argument("--port", help="serial port; default: FIXTUREACTION_PORT or autodetect")
    parser.add_argument("--profile", help="profile to load: aliases, limits, interlocks")
    parser.add_argument("--config", help="hardware configuration to load")
    parser.add_argument(
        "--allow-config", action="store_true", help="let the agent change the configuration"
    )
    args = parser.parse_args()

    def load(path: str | None) -> dict[str, Any] | None:
        return json.loads(Path(path).read_text(encoding="utf-8")) if path else None

    build_server(args.port, load(args.profile), load(args.config), args.allow_config).run("stdio")


if __name__ == "__main__":
    main()
