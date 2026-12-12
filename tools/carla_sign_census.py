#!/usr/bin/env python3
"""
carla_sign_census.py - do the server's sign actors match the OpenDRIVE signals?

Counts every traffic.* actor by type id, pairs each speed-limit actor with the
nearest OpenDRIVE speed-limit landmark (type 274) within 3 m, and reports how
many type ids carry that landmark's limit. Stop and yield actors are compared
with their landmarks (206, 205) by distance.

    python tools/carla_sign_census.py
    python tools/carla_sign_census.py --selftest      # offline, no server
"""

from __future__ import annotations

import argparse
import collections
import math
import sys

MATCH_M = 3.0


def nearest(points: list[tuple[float, float]], x: float, y: float) -> tuple[int, float]:
    """Index and planar distance of the point nearest (x, y); (-1, inf) without points."""
    best, best_d = -1, math.inf
    for i, (px, py) in enumerate(points):
        d = math.hypot(px - x, py - y)
        if d < best_d:
            best, best_d = i, d
    return best, best_d


def speed_of_type_id(type_id: str) -> int | None:
    """km/h of a traffic.speed_limit.<km/h> type id, None for any other type id."""
    prefix = "traffic.speed_limit."
    if not type_id.startswith(prefix):
        return None
    try:
        return int(type_id[len(prefix) :])
    except ValueError:
        return None


def distance_band(d: float) -> str:
    return "<=3 m" if d <= MATCH_M else ("<=10 m" if d <= 10.0 else ">10 m")


def selftest() -> int:
    assert nearest([(0.0, 0.0), (10.0, 0.0)], 9.0, 1.0) == (1, math.hypot(1.0, 1.0))
    assert nearest([], 0.0, 0.0) == (-1, math.inf)
    assert speed_of_type_id("traffic.speed_limit.50") == 50
    assert speed_of_type_id("traffic.speed_limit.x") is None
    assert speed_of_type_id("traffic.stop") is None
    assert [distance_band(d) for d in (0.5, 3.0, 7.0, 40.0)] == [
        "<=3 m",
        "<=3 m",
        "<=10 m",
        ">10 m",
    ]
    print(
        "selftest passed - nearest landmark, type id speed and distance bands verified"
    )
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=2000)
    ap.add_argument("--timeout", type=float, default=120.0)
    ap.add_argument(
        "--selftest", action="store_true", help="check the matching offline and exit"
    )
    args = ap.parse_args()
    if args.selftest:
        return selftest()

    import carla

    client = carla.Client(args.host, args.port)
    client.set_timeout(args.timeout)
    world = client.get_world()
    cmap = world.get_map()
    actors = [a for a in world.get_actors() if a.type_id.startswith("traffic.")]
    print(
        f"map {cmap.name}: traffic actors by type id "
        f"{dict(sorted(collections.Counter(a.type_id for a in actors).items()))}"
    )

    speed_lms = cmap.get_all_landmarks_of_type("274")
    pts = [(lm.transform.location.x, lm.transform.location.y) for lm in speed_lms]
    pairs: collections.Counter = collections.Counter()
    unmatched = 0
    for a in actors:
        if speed_of_type_id(a.type_id) is None and a.type_id != "traffic.unknown":
            continue
        loc = a.get_location()
        i, d = nearest(pts, loc.x, loc.y)
        if d > MATCH_M:
            unmatched += 1
            continue
        pairs[(a.type_id, round(speed_lms[i].value))] += 1
    agree = sum(n for (tid, kmh), n in pairs.items() if speed_of_type_id(tid) == kmh)
    print(
        f"speed-limit actors whose type id carries the nearest landmark's limit: {agree}/{sum(pairs.values())} "
        f"({unmatched} without a landmark within {MATCH_M:.0f} m)"
    )
    for (tid, kmh), n in sorted(pairs.items()):
        print(f"   {tid:26s} at a {kmh:3d} km/h landmark: {n}")

    for kind, code in (("traffic.stop", "206"), ("traffic.yield", "205")):
        lms = cmap.get_all_landmarks_of_type(code)
        lpts = [(lm.transform.location.x, lm.transform.location.y) for lm in lms]
        bands = collections.Counter()
        for a in actors:
            if a.type_id == kind:
                loc = a.get_location()
                bands[distance_band(nearest(lpts, loc.x, loc.y)[1])] += 1
        print(
            f"{kind}: {sum(bands.values())} actors, {len({lm.id for lm in lms})} OpenDRIVE signals "
            f"(type {code}); nearest landmark {dict(sorted(bands.items()))}"
        )
    return 0


if __name__ == "__main__":
    sys.exit(main())
