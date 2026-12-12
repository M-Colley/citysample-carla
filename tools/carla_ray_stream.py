#!/usr/bin/env python3
"""
carla_ray_stream.py - do world.cast_ray() rays far from every streaming source hit the road?

Casts vertical rays onto spawn points farther than --distance from the
spectator, first with carla.Streaming.RayAutoStream 0 and then with 1 (in that
order: cells streamed for a ray stay loaded for RayStreamKeepSeconds). A ray
passes when one of its hits lies within 3 m of the road height. Run it before
spawning a hero, whose streaming source would load the cells.

    python tools/carla_ray_stream.py --distance 700 --rays 6
    python tools/carla_ray_stream.py --selftest      # offline, no server
"""

from __future__ import annotations

import argparse
import math
import sys
import time

from carla_console import send

ROAD_TOL_M = 3.0
# Labels of the road surface. A ray far from every streaming source otherwise
# stops on unstreamed ground ("Static") about 1 m below the road.
ROAD_LABELS = ("Roads", "RoadLines")


def far_targets(
    points: list[tuple[float, float, float]],
    origin: tuple[float, float, float],
    min_dist: float,
    n: int,
) -> list[tuple[float, float, float]]:
    """n points spread over those farther than min_dist from origin, farthest first."""
    far = sorted(
        (p for p in points if math.dist(p, origin) > min_dist),
        key=lambda p: -math.dist(p, origin),
    )
    step = max(1, len(far) // max(1, n))
    return far[::step][:n]


def hits_road(hits: list[tuple[str, float]], road_z: float) -> bool:
    """Whether any (label, z) hit is road surface within ROAD_TOL_M of the road."""
    return any(
        label in ROAD_LABELS and abs(z - road_z) < ROAD_TOL_M for label, z in hits
    )


def selftest() -> int:
    pts = [(float(x), 0.0, 0.0) for x in range(0, 1000, 100)]
    assert far_targets(pts, (0.0, 0.0, 0.0), 450.0, 2) == [
        (900.0, 0.0, 0.0),
        (700.0, 0.0, 0.0),
    ]
    assert far_targets(pts, (0.0, 0.0, 0.0), 5000.0, 3) == []
    assert hits_road([("Buildings", 25.0), ("Roads", 1.0)], 0.0)
    assert not hits_road([("Roads", 25.0)], 0.0)
    assert not hits_road([("Static", 0.0)], 1.1)
    assert not hits_road([], 0.0)
    print("selftest passed - far target spread and road hit test verified")
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=2000)
    ap.add_argument("--timeout", type=float, default=120.0)
    ap.add_argument(
        "--distance",
        type=float,
        default=700.0,
        help="minimum distance from the spectator (m)",
    )
    ap.add_argument("--rays", type=int, default=6)
    ap.add_argument(
        "--selftest",
        action="store_true",
        help="check the target choice offline and exit",
    )
    args = ap.parse_args()
    if args.selftest:
        return selftest()

    import carla

    client = carla.Client(args.host, args.port)
    client.set_timeout(args.timeout)
    world = client.get_world()
    spec = world.get_spectator().get_transform().location
    heroes = [
        a
        for a in world.get_actors().filter("vehicle.*")
        if a.attributes.get("role_name") == "hero"
    ]
    spawns = [
        (sp.location.x, sp.location.y, sp.location.z)
        for sp in world.get_map().get_spawn_points()
    ]
    targets = far_targets(spawns, (spec.x, spec.y, spec.z), args.distance, args.rays)
    print(
        f"spectator at ({spec.x:.0f}, {spec.y:.0f}), {len(heroes)} hero(es), "
        f"{len(targets)} rays onto spawn points beyond {args.distance:.0f} m"
    )
    failed = False
    for mode in (0, 1):
        if not send(f"carla.Streaming.RayAutoStream {mode}", args.host, args.port):
            print(f"could not set carla.Streaming.RayAutoStream {mode}")
            return 1
        ok = 0
        for x, y, z in targets:
            t0 = time.time()
            hits = world.cast_ray(
                carla.Location(x, y, z + 60.0), carla.Location(x, y, z - 30.0)
            )
            dt = time.time() - t0
            road = hits_road([(str(h.label), h.location.z) for h in hits], z)
            ok += road
            first = f"{hits[0].label} at z {hits[0].location.z:.1f}" if hits else "-"
            print(
                f"  RayAutoStream {mode}: ({x:7.0f}, {y:7.0f}) {math.dist((x, y, z), (spec.x, spec.y, spec.z)):5.0f} m away: "
                f"{len(hits):2d} hits, first {first}, road z {z:.1f}, {dt:5.2f} s {'ROAD' if road else 'MISS'}"
            )
        print(
            f"RayAutoStream {mode}: {ok}/{len(targets)} rays hit the road surface (Roads or RoadLines)"
        )
        failed = mode == 1 and ok < len(targets)
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
