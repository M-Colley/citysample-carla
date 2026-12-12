#!/usr/bin/env python3
"""
carla_mass_flow.py - does Epic's MassTraffic keep moving, and do the lights cycle?

Once per cycle (about 70 s) it prints how many mirrored Mass vehicles moved
more than 1 m in 10 s, the same count among the 150 vehicles nearest the
spectator (the proxy window of v1.5.0), and how many traffic lights changed
state in 60 s. Needs `carla.MassBridge.Enable 1`, which mirrors every Mass
vehicle by default (`carla.MassBridge.MaxProxies -1`).

    python tools/carla_mass_flow.py --cycles 7
    python tools/carla_mass_flow.py --selftest      # offline, no server

KNOWN-LIMITATIONS.md section 3 reports its figures for SyncTrafficLights 1 and 2.
"""

from __future__ import annotations

import argparse
import math
import sys
import time

MOVE_M = 1.0
NEAREST = 150


def moved_ids(
    before: dict[int, tuple[float, float, float]],
    after: dict[int, tuple[float, float, float]],
    min_move_m: float = MOVE_M,
) -> tuple[set[int], list[int]]:
    """Vehicles present in both samples, and those of them that moved more than min_move_m."""
    kept = [i for i in before if i in after]
    return {i for i in kept if math.dist(before[i], after[i]) > min_move_m}, kept


def nearest_ids(
    kept: list[int],
    positions: dict[int, tuple[float, float, float]],
    origin: tuple[float, float, float],
    n: int = NEAREST,
) -> set[int]:
    """The n vehicles of kept nearest origin."""
    return set(sorted(kept, key=lambda i: math.dist(positions[i], origin))[:n])


def changed_count(history: dict[int, set[str]]) -> int:
    """Lights that showed more than one state."""
    return sum(1 for states in history.values() if len(states) > 1)


def selftest() -> int:
    before = {
        1: (0.0, 0.0, 0.0),
        2: (10.0, 0.0, 0.0),
        3: (500.0, 0.0, 0.0),
        4: (0.0, 0.0, 0.0),
    }
    after = {
        1: (0.5, 0.0, 0.0),
        2: (14.0, 0.0, 0.0),
        3: (500.0, 3.0, 0.0),
        5: (1.0, 1.0, 0.0),
    }
    moved, kept = moved_ids(before, after)
    assert kept == [1, 2, 3], kept
    assert moved == {2, 3}, moved
    assert nearest_ids(kept, before, (0.0, 0.0, 0.0), n=2) == {1, 2}
    assert (
        changed_count({7: {"Red"}, 8: {"Red", "Green"}, 9: {"Green", "Yellow", "Red"}})
        == 2
    )
    print("selftest passed - moved, kept, nearest and changed counts verified")
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    ap.add_argument(
        "--cycles", type=int, default=7, help="report lines to print (about 70 s each)"
    )
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=2000)
    ap.add_argument(
        "--selftest", action="store_true", help="check the counting offline and exit"
    )
    args = ap.parse_args()
    if args.selftest:
        return selftest()

    import carla

    client = carla.Client(args.host, args.port)
    client.set_timeout(60.0)
    world = client.get_world()
    lights = list(world.get_actors().filter("traffic.traffic_light"))

    def positions() -> dict[int, tuple[float, float, float]]:
        out = {}
        for actor in world.get_actors():
            if actor.type_id.startswith("vehicle.mass."):
                loc = actor.get_transform().location
                out[actor.id] = (loc.x, loc.y, loc.z)
        return out

    for _ in range(args.cycles):
        before = positions()
        spec = world.get_spectator().get_transform().location
        time.sleep(10)
        moved, kept = moved_ids(before, positions())
        near = nearest_ids(kept, before, (spec.x, spec.y, spec.z))
        history = {t.id: {str(t.get_state())} for t in lights}
        for _ in range(4):
            time.sleep(15)
            for t in lights:
                history[t.id].add(str(t.get_state()))
        sim = world.get_snapshot().timestamp.elapsed_seconds
        print(
            f"{time.strftime('%H:%M:%S')} sim {sim:7.1f} s: vehicles moved {len(moved)}/{len(kept)} in 10 s "
            f"({NEAREST} nearest the spectator: {len(moved & near)}/{len(near)}), "
            f"lights changed {changed_count(history)}/{len(lights)} in 60 s",
            flush=True,
        )
    return 0


if __name__ == "__main__":
    sys.exit(main())
