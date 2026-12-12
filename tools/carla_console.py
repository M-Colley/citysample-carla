"""Run Unreal console commands on a running CARLA server.

Changes `carla.MassBridge.*`, `carla.Streaming.*` and other console variables
without restarting the server, for example:

    python tools/carla_console.py "carla.MassBridge.SyncTrafficLights 2"
    python tools/carla_console.py "carla.MassBridge.RightOfWay 0" "stat unit"

The CARLA Python API does not expose the server's `console_command` RPC, so
this script sends the msgpack-RPC request itself and needs no dependency.
"""

from __future__ import annotations

import argparse
import socket
import struct
import sys


def _pack_str(data: bytes) -> bytes:
    if len(data) <= 0x1F:
        return bytes([0xA0 | len(data)]) + data
    if len(data) <= 0xFF:
        return b"\xd9" + struct.pack("B", len(data)) + data
    return b"\xda" + struct.pack(">H", len(data)) + data


def pack_console_command(cmd: str, msgid: int = 1) -> bytes:
    """msgpack-RPC request [0, msgid, "console_command", [[False], cmd]]."""
    if not 0 <= msgid <= 0x7F:
        raise ValueError("msgid must fit a positive fixint")
    return (
        b"\x94\x00"
        + struct.pack("B", msgid)
        + _pack_str(b"console_command")
        + b"\x92\x91\xc2"
        + _pack_str(cmd.encode("utf-8"))
    )


def reply_ok(reply: bytes, msgid: int = 1) -> bool:
    """True for a response [1, msgid, nil, result] without an error."""
    return len(reply) >= 4 and reply[:4] == bytes([0x94, 0x01, msgid, 0xC0])


def send(
    cmd: str, host: str = "localhost", port: int = 2000, timeout: float = 20.0
) -> bool:
    with socket.create_connection((host, port), timeout=timeout) as sock:
        sock.sendall(pack_console_command(cmd))
        return reply_ok(sock.recv(1 << 16))


def selftest() -> None:
    packed = pack_console_command("stat fps")
    assert packed == b"\x94\x00\x01\xafconsole_command\x92\x91\xc2\xa8stat fps", packed
    long_cmd = "x" * 40
    assert pack_console_command(long_cmd)[-42:] == b"\xd9\x28" + long_cmd.encode()
    assert reply_ok(b"\x94\x01\x01\xc0\xc3")
    assert not reply_ok(b"\x94\x01\x01\xa5error")
    print("carla_console selftest: OK")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument(
        "commands", nargs="*", help="console commands, one per argument"
    )
    parser.add_argument("--host", default="localhost")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument(
        "--selftest", action="store_true", help="check the encoder, no server needed"
    )
    args = parser.parse_args()
    if args.selftest:
        selftest()
        return 0
    if not args.commands:
        parser.error("give at least one command")
    failed = 0
    for cmd in args.commands:
        ok = send(cmd, args.host, args.port)
        print(f"{'ok   ' if ok else 'ERROR'} {cmd}")
        failed += not ok
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
