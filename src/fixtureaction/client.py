"""JSON-RPC client for the fixture. Thread-safe, one request at a time."""

from __future__ import annotations

import itertools
import json
import os
import threading
import time
from collections import deque
from typing import Any, Self

import serial
from serial.tools import list_ports

# Must match firmware/target/usb_descriptors.c.
USB_VID = 0xCAFE
USB_PID = 0x4641
ST_VID = 0x0483
# Of the ST-LINK port; must match firmware/target/uart.cc. Native USB ignores it.
BAUDRATE = 230400


class FixtureError(Exception):
    """Anything that went wrong with the fixture."""


class FixtureLostError(FixtureError):
    """The connection is gone. The board takes itself to its safe state."""


class RpcError(FixtureError):
    """The board refused a request."""

    def __init__(self, error: dict[str, Any]):
        self.code = error.get("code")
        self.kind = (error.get("data") or {}).get("kind", "error")
        self.message = error.get("message", "")
        super().__init__(f"{self.kind}: {self.message}")


def find_port() -> str:
    """The port from FIXTUREACTION_PORT, or the only connected board."""
    if port := os.environ.get("FIXTUREACTION_PORT"):
        return port
    ports = [p.device for p in list_ports.comports() if (p.vid, p.pid) == (USB_VID, USB_PID)]
    if not ports:
        raise FixtureError(
            "no fixture found; over an ST-LINK, name the port (--port or FIXTUREACTION_PORT)"
        )
    if len(ports) > 1:
        raise FixtureError(f"several fixtures found, choose one: {', '.join(ports)}")
    return ports[0]


class FixtureClient:
    def __init__(self, port: str | None = None, timeout_s: float = 3.0):
        self.timeout_s = timeout_s
        self.events: deque[dict[str, Any]] = deque(maxlen=200)
        self._ids = itertools.count(1)
        self._lock = threading.RLock()
        self._buffer = b""
        self._stop = threading.Event()
        self._keepalive: threading.Thread | None = None
        try:
            # Exclusive: two clients on one port would steal each other's answers.
            self._serial = serial.Serial(
                port or find_port(),
                baudrate=BAUDRATE,
                timeout=0.05,
                write_timeout=timeout_s,
                exclusive=True,
            )
        except serial.SerialException as e:
            raise FixtureError(f"cannot open the fixture: {e}") from e

        try:
            self._synchronize()
        except FixtureError:
            self._serial.close()
            raise

    def _synchronize(self) -> None:
        """Pings until answered: an ST-LINK loses data while its port is being opened."""
        timeout_s, self.timeout_s = self.timeout_s, 0.3
        try:
            for attempt in range(10):
                try:
                    # Ends whatever an earlier client left half sent.
                    self._write(b"\n")
                    self.call("system.ping")
                    return
                except FixtureLostError:
                    raise
                except FixtureError:  # no answer, or a complaint about garbage
                    if attempt == 9:
                        raise
        finally:
            self.timeout_s = timeout_s

    def _write(self, data: bytes) -> None:
        try:
            self._serial.write(data)
        except (OSError, TypeError) as e:
            self._serial.close()
            raise FixtureLostError(f"connection to the fixture lost: {e}") from e

    def __enter__(self) -> Self:
        return self

    def __exit__(self, *_: object) -> None:
        self.close()

    def close(self) -> None:
        self._stop.set()
        if self._keepalive and self._keepalive is not threading.current_thread():
            self._keepalive.join()
        with self._lock:
            self._serial.close()

    @property
    def lost(self) -> bool:
        return not self._serial.is_open

    def call(self, method: str, **params: Any) -> Any:
        """Calls a method. Parameters that are None are left out."""
        params = {k: v for k, v in params.items() if v is not None}
        with self._lock:
            request_id = next(self._ids)
            request = {"jsonrpc": "2.0", "id": request_id, "method": method, "params": params}
            data = json.dumps(request, separators=(",", ":"), allow_nan=False)
            deadline = time.monotonic() + self.timeout_s
            self._write(data.encode() + b"\n")
            try:
                while time.monotonic() < deadline:
                    message = self._read_message()
                    if message is None:
                        continue
                    if "method" in message:
                        self.events.append(message)
                    elif message.get("id") == request_id or (
                        message.get("id") is None and "error" in message
                    ):
                        # A null id means the board could not read this request.
                        if "error" in message:
                            raise RpcError(message["error"])
                        return message.get("result")
            # pyserial lets OSError, and TypeError for a closed port, through.
            except (OSError, TypeError) as e:
                self._serial.close()
                raise FixtureLostError(f"connection to the fixture lost: {e}") from e
        raise FixtureError(f"no answer to {method} within {self.timeout_s:g} s")

    def poll_events(self, wait_s: float = 0.0) -> list[dict[str, Any]]:
        """Returns and forgets the events so far, waiting for one if there is none."""
        deadline = time.monotonic() + wait_s
        while True:
            # Short, so that the keepalive gets its turn.
            with self._lock:
                try:
                    message = self._read_message()
                except (OSError, TypeError) as e:
                    self._serial.close()
                    raise FixtureLostError(f"connection to the fixture lost: {e}") from e
                if message and "method" in message:
                    self.events.append(message)
                if self.events or time.monotonic() >= deadline:
                    events = list(self.events)
                    self.events.clear()
                    return events
            time.sleep(0.005)

    def measure_latency(
        self, stimulus: dict[str, Any], response: dict[str, Any], timeout_ms: int
    ) -> dict[str, Any]:
        """Runs measure.latency and waits for its result."""
        self.call("measure.latency", stimulus=stimulus, response=response, timeout_ms=timeout_ms)
        deadline = time.monotonic() + timeout_ms / 1000 + self.timeout_s
        while time.monotonic() < deadline:
            result = self.call("measure.result")
            if result["status"] != "running":
                return result
            time.sleep(0.02)
        raise FixtureError("the measurement did not end")

    def capture_adc(self, channel: str, count: int, every_ms: int = 1) -> list[float]:
        """Records `count` samples from now on and returns them in volts."""
        self.call("adc.capture", channel=channel, count=count, every_ms=every_ms)
        return self.fetch_adc(channel, wait_s=count * every_ms / 1000 + self.timeout_s)

    def fetch_adc(self, channel: str, wait_s: float = 0) -> list[float]:
        """The samples of a capture, also one started by a sequence."""
        deadline = time.monotonic() + wait_s
        volts: list[float] = []
        while True:
            r = self.call("adc.fetch", channel=channel, offset=len(volts))
            volts += r["volts"]
            if len(volts) >= r["count"]:
                return volts
            if not r["volts"]:
                if time.monotonic() >= deadline:
                    raise FixtureError(f"{channel} has {len(volts)} of {r['count']} samples")
                time.sleep(0.02)

    def hold_lease(self, ms: int = 5000) -> None:
        """Has the board go safe when this process dies, and pings it until then."""
        self.call("system.lease", ms=ms)
        if self._keepalive is None:
            self._keepalive = threading.Thread(
                target=self._ping_loop, args=(ms / 5000,), daemon=True
            )
            self._keepalive.start()

    def _ping_loop(self, interval_s: float) -> None:
        while not self._stop.wait(interval_s):
            try:
                self.call("system.ping")
            except FixtureLostError:
                return
            except FixtureError:
                pass  # the next call tells the user

    def _read_message(self) -> dict[str, Any] | None:
        """One JSON object, or None after a short wait."""
        if b"\n" not in self._buffer:
            self._buffer += self._serial.read(max(1, self._serial.in_waiting))
        line, newline, rest = self._buffer.partition(b"\n")
        if not newline:
            return None
        self._buffer = rest
        try:
            message = json.loads(line)
        except ValueError:
            return None  # half a line, from before we connected
        return message if isinstance(message, dict) else None
