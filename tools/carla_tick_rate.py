"""Measure the server tick rate under console-set conditions.

Each condition is "label|command;command". The tool runs the console commands
through carla_console.py, waits 3 s, counts server frames for --seconds of wall
time, and prints the rate with the Mass proxy counts:

    python tools/carla_tick_rate.py "all proxies|" \\
        "v1.5.0 caps|carla.MassBridge.MaxProxies 150;carla.MassBridge.MaxWalkers 100" \\
        "all proxies again|carla.MassBridge.MaxProxies -1;carla.MassBridge.MaxWalkers -1"

Mass proxies have actor ids >= 0x80000000 until a client takes control of them.
"""

from __future__ import annotations

import argparse
import sys
import time

from carla_console import send

DORMANT_ID_BASE = 0x80000000


def parse_condition(spec: str) -> tuple[str, list[str]]:
    label, _, commands = spec.partition("|")
    return label, [c.strip() for c in commands.split(";") if c.strip()]


def tick_rate(world, seconds: float) -> tuple[float, float, float]:
    """Server frames per wall second, simulated per wall second, and simulation time."""
    snap = world.wait_for_tick()
    t0, f0, s0 = time.time(), snap.frame, snap.timestamp.elapsed_seconds
    while time.time() - t0 < seconds:
        snap = world.wait_for_tick()
    wall = time.time() - t0
    sim = snap.timestamp.elapsed_seconds
    return (snap.frame - f0) / wall, (sim - s0) / wall, sim


def selftest() -> None:
    assert parse_condition("all proxies|") == ("all proxies", [])
    assert parse_condition("caps|a 1; b 2;") == ("caps", ["a 1", "b 2"])
    print("selftest ok")


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("conditions", nargs="*", help='"label|command;command"')
    ap.add_argument("--host", default="localhost")
    ap.add_argument("--port", type=int, default=2000)
    ap.add_argument("--seconds", type=float, default=30.0)
    ap.add_argument("--selftest", action="store_true")
    args = ap.parse_args()
    if args.selftest:
        selftest()
        return 0
    if not args.conditions:
        ap.error("give at least one condition")

    import carla

    client = carla.Client(args.host, args.port)
    client.set_timeout(300.0)
    world = client.get_world()
    print(f"map: {world.get_map().name}")
    for spec in args.conditions:
        label, commands = parse_condition(spec)
        for command in commands:
            ok = send(command, args.host, args.port)
            print(f"  {'ok  ' if ok else 'FAIL'}  {command}")
        time.sleep(3.0)
        hz, sim_per_wall, sim = tick_rate(world, args.seconds)
        actors = world.get_actors()
        vehicles = sum(
            1
            for a in actors
            if a.id >= DORMANT_ID_BASE and a.type_id.startswith("vehicle.")
        )
        walkers = sum(
            1
            for a in actors
            if a.id >= DORMANT_ID_BASE and a.type_id.startswith("walker.")
        )
        print(
            f"{label:28s} {hz:6.1f} Hz  sim/wall {sim_per_wall:5.2f}  sim t {sim:7.1f} s  "
            f"mass vehicles {vehicles}  mass walkers {walkers}",
            flush=True,
        )
    return 0


if __name__ == "__main__":
    sys.exit(main())
