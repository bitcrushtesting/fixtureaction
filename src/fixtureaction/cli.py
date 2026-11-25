"""Command line: fixtureaction call freq.start channel=FREQ1 hz=1000"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path
from typing import Any

from serial.tools import list_ports

from .client import ST_VID, USB_PID, USB_VID, FixtureClient, FixtureError


def parse_params(args: list[str]) -> dict[str, Any]:
    """key=value pairs (values are JSON, else text), one JSON object, or @file."""
    if len(args) == 1 and args[0].startswith("@"):
        args = [Path(args[0][1:]).read_text(encoding="utf-8")]
    if len(args) == 1 and args[0].lstrip().startswith("{"):
        return json.loads(args[0])
    params: dict[str, Any] = {}
    for arg in args:
        key, eq, value = arg.partition("=")
        if not eq:
            raise ValueError(f"expected key=value, got '{arg}'")
        try:
            params[key] = json.loads(value)
        except ValueError:
            params[key] = value
    return params


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="fixtureaction", description=__doc__)
    parser.add_argument("--port", help="serial port; default: FIXTUREACTION_PORT or autodetect")
    commands = parser.add_subparsers(dest="command", required=True)
    commands.add_parser("ports", help="list connected fixtures")
    commands.add_parser("methods", help="list the methods of the board")
    commands.add_parser("state", help="show what every output is doing")
    commands.add_parser("safe", help="take all outputs to their safe state")
    call = commands.add_parser("call", help="call a method")
    call.add_argument("method")
    call.add_argument("params", nargs="*", help="key=value ..., a JSON object, or @file.json")
    load = commands.add_parser("load", help="load a profile")
    load.add_argument("profile")
    conf = commands.add_parser("config", help="show, load or erase the hardware configuration")
    conf.add_argument("action", choices=["show", "load", "erase"])
    conf.add_argument("file", nargs="?")
    conf.add_argument("--save", action="store_true", help="keep it over a power cycle")
    listen = commands.add_parser("events", help="print events")
    listen.add_argument("--seconds", type=float, default=float("inf"))
    args = parser.parse_args(argv)
    if args.command == "config" and (args.action == "load") != bool(args.file):
        parser.error("config load needs a file; show and erase take none")

    try:
        if args.command == "ports":
            for p in list_ports.comports():
                if (p.vid, p.pid) == (USB_VID, USB_PID):
                    print(p.device, p.serial_number)
                elif p.vid == ST_VID:
                    print(p.device, p.serial_number, "(ST-LINK; may be a fixture, use --port)")
            return 0
        with FixtureClient(args.port) as fixture:
            if args.command == "methods":
                for m in fixture.call("rpc.methods")["methods"]:
                    print(f"{m['method']}({m['params']})\n    {m['description']}")
                return 0
            if args.command == "state":
                state = fixture.call("system.state")
                for c in state.pop("channels"):
                    name = c.pop("channel")
                    print(f"{name:6}", "  ".join(f"{k}={v}" for k, v in c.items()))
                print("  ".join(f"{k}={v}" for k, v in state.items()))
                return 0
            if args.command == "events":
                left = args.seconds
                while left > 0:
                    for event in fixture.poll_events(min(1.0, left)):
                        print(json.dumps(event), flush=True)
                    left -= 1.0
                return 0
            if args.command == "load":
                params = json.loads(Path(args.profile).read_text(encoding="utf-8"))
                result = fixture.call("profile.load", **params)
            elif args.command == "config":
                if args.action == "load":
                    config = json.loads(Path(args.file).read_text(encoding="utf-8"))
                    result = fixture.call("config.load", config=config, save=args.save)
                else:
                    result = fixture.call("config.get" if args.action == "show" else "config.erase")
            elif args.command == "safe":
                result = fixture.call("system.safe")
            else:
                result = fixture.call(args.method, **parse_params(args.params))
            print(json.dumps(result, indent=2))
            return 0
    except (FixtureError, ValueError, OSError) as e:
        print(f"error: {e}", file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        return 130


if __name__ == "__main__":
    sys.exit(main())
