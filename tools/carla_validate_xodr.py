#!/usr/bin/env python3
"""
carla_validate_xodr.py - build a drivable CARLA world from an OpenDRIVE file and
check that the road network actually works.

This is the decisive test for the City Sample extraction. CARLA's
``generate_opendrive_world()`` builds road meshes, lane markings and a full
routing graph from an .xodr alone - no geometry import, no custom map package,
no UE 5.8 build. If the traffic manager can route vehicles on it, the extracted
network is correct and everything that remains is a content problem.

    python tools/carla_validate_xodr.py SmallCity.xodr
    python tools/carla_validate_xodr.py SmallCity.xodr --vehicles 30 --ticks 200
    python tools/carla_validate_xodr.py SmallCity.xodr --offline [--baseline old.xodr]
    python tools/carla_validate_xodr.py --selftest      # offline, needs the carla module

Start the CARLA server first:
    D:\\carla\\CARLA_0.9.16\\CarlaUE4.exe -RenderOffScreen
"""

from __future__ import annotations

import argparse
import math
import random
import sys
import time

try:
    import carla
except ImportError:
    print(
        "carla module not installed. Use the venv:\n"
        "  python tools/carla_validate_xodr.py <file.xodr>",
        file=sys.stderr,
    )
    raise SystemExit(2)


def read_xodr(path: str) -> str:
    """Read the .xodr, tolerating the UTF-16 our UE exporter chain can produce."""
    with open(path, "rb") as fh:
        raw = fh.read()
    for enc in ("utf-8-sig", "utf-8", "utf-16", "utf-16-le"):
        try:
            text = raw.decode(enc)
            if "<OpenDRIVE" in text:
                return text
        except (UnicodeDecodeError, UnicodeError):
            continue
    raise ValueError(f"{path} does not look like OpenDRIVE in any known encoding")


def route_reach(
    cmap, spawns, walks: int = 200, metres: float = 500.0, step: float = 5.0
) -> list[float]:
    """How far random drives along waypoint.next() get from random spawn points.

    Pure topology - no physics, no traffic manager. Counting segments and spawn
    points cannot tell a working network from one where no junction can be
    entered: both report thousands of each. A walk can. This is the test that
    was missing when every junction approach in the exported city resolved to
    a dead end and the TM silently destroyed the vehicles reaching them.
    """
    rng = random.Random(0)
    out = []
    for _ in range(walks):
        wp = cmap.get_waypoint(rng.choice(spawns).location)
        dist = 0.0
        while wp is not None and dist < metres:
            nxt = wp.next(step)
            if not nxt:
                break
            wp = rng.choice(nxt)
            dist += step
        out.append(dist)
    return out


def offline_topology(
    xodr_text: str, step: float = 2.0, border_m: float = 100.0
) -> dict:
    """Server-free topology census of an OpenDRIVE text via ``carla.Map``.

    Builds the map in memory and walks every ``generate_waypoints(step)``
    waypoint, so no server, no mesh and no physics are involved. Reports what
    the routing graph looks like to LibCarla:

    * ``dead_ends``: driving lanes (keyed road, section, lane) whose last
      waypoint has no ``next()``. ``dead_ends_interior`` excludes those within
      ``border_m`` of the bounding box of all waypoints (roads that legitimately
      end at the map border).
    * ``junction_lanes_entered`` / ``junctions_entered``: lanes outside a
      junction that have a ``next()`` inside one, and how many distinct
      junctions that reaches, against ``junctions_total`` seen in waypoints.
    * ``unreachable_lanes``: driving lanes that no other lane or junction
      leads into (no waypoint of another lane has them in ``next()``) and that
      no permitted lane change reaches; the ``_interior`` variant skips lanes
      whose first waypoint is within ``border_m`` of the map border, where a
      road legitimately starts. A pocket lane that opens from width 0 has no
      predecessor: it is entered by a lane change, which its road marks allow
      from the 60 % width point on (``reached_by_lane_change`` counts those
      lanes). ``_unreachable`` holds the (road, section, lane) keys.
    * ``lane_change_wps`` and ``neighbour_asymmetric``: waypoints whose
      ``get_right_lane()`` does not map back through ``get_left_lane()`` (and
      the converse).
    """
    cmap = carla.Map("offline", xodr_text)
    wps = [
        w
        for w in cmap.generate_waypoints(step)
        if w.lane_type == carla.LaneType.Driving
    ]
    xs = [w.transform.location.x for w in wps] or [0.0]
    ys = [w.transform.location.y for w in wps] or [0.0]
    x0, x1, y0, y1 = min(xs), max(xs), min(ys), max(ys)

    def lane_key(w):
        return (w.road_id, w.section_id, w.lane_id)

    def near_border(loc):
        return (
            loc.x < x0 + border_m
            or loc.x > x1 - border_m
            or loc.y < y0 + border_m
            or loc.y > y1 - border_m
        )

    lanes, dead, entered, junctions_seen, junctions_hit = set(), {}, set(), set(), set()
    reached: set = set()
    reached_lc: set = set()
    first_wp: dict = {}
    lc_left = lc_right = lc_both = asym = 0
    for w in wps:
        key = lane_key(w)
        lanes.add(key)
        if key not in first_wp or w.s < first_wp[key][0]:
            first_wp[key] = (w.s, w.transform.location)
        if w.is_junction:
            junctions_seen.add(w.junction_id)
        nxt = w.next(step)
        if not nxt:
            dead.setdefault(key, w.transform.location)
        else:
            for n in nxt:
                if lane_key(n) != key:
                    reached.add(lane_key(n))
        if nxt and not w.is_junction:
            for n in nxt:
                if n.is_junction:
                    entered.add(key)
                    junctions_hit.add(n.junction_id)
        lc = str(w.lane_change)
        if lc == "Left":
            lc_left += 1
        elif lc == "Right":
            lc_right += 1
        elif lc == "Both":
            lc_both += 1
        for nb, back, allowed in (
            (w.get_right_lane(), "get_left_lane", lc in ("Right", "Both")),
            (w.get_left_lane(), "get_right_lane", lc in ("Left", "Both")),
        ):
            if nb is not None and nb.lane_type == carla.LaneType.Driving:
                r = getattr(nb, back)()
                if r is None or lane_key(r) != key:
                    asym += 1
                if allowed and nb.lane_id * w.lane_id > 0:
                    reached_lc.add(lane_key(nb))
    interior = {k: v for k, v in dead.items() if not near_border(v)}
    unreachable = lanes - reached - reached_lc
    unreachable_interior = {k for k in unreachable if not near_border(first_wp[k][1])}
    return {
        "waypoints": len(wps),
        "lanes": len(lanes),
        "dead_ends": len(dead),
        "dead_ends_interior": len(interior),
        "dead_end_locations": [(v.x, v.y) for v in interior.values()],
        "unreachable_lanes": len(unreachable),
        "unreachable_lanes_interior": len(unreachable_interior),
        "reached_by_lane_change": len((reached_lc - reached) & lanes),
        "unreachable_locations": [
            (first_wp[k][1].x, first_wp[k][1].y) for k in unreachable_interior
        ],
        "junction_lanes_entered": len(entered),
        "junctions_entered": len(junctions_hit),
        "junctions_total": len(junctions_seen),
        "lane_change_wps": lc_left + lc_right + lc_both,
        "lane_change_both": lc_both,
        "neighbour_asymmetric": asym,
        "_unreachable": unreachable,
        "_map": cmap,
        "_starts": [w.transform for w in wps[:: max(1, len(wps) // 400)]],
    }


def offline_report(label: str, topo: dict) -> None:
    print(f"{label}:")
    for k in (
        "waypoints",
        "lanes",
        "dead_ends",
        "dead_ends_interior",
        "unreachable_lanes",
        "unreachable_lanes_interior",
        "reached_by_lane_change",
        "junction_lanes_entered",
        "junctions_entered",
        "junctions_total",
        "lane_change_wps",
        "lane_change_both",
        "neighbour_asymmetric",
    ):
        print(f"  {k:<24}: {topo[k]:,}")
    reach = sorted(route_reach(topo["_map"], topo["_starts"], walks=400))
    far = sum(1 for d in reach if d >= 500.0)
    print(
        f"  {'route_reach_500m':<24}: {far}/{len(reach)} (median {reach[len(reach) // 2]:.0f} m)"
    )


def new_dead_ends(
    base: dict, new: dict, tol: float = 10.0
) -> list[tuple[float, float]]:
    """Interior dead ends of `new` with no baseline dead end within `tol` metres."""
    cell = tol
    grid: dict[tuple[int, int], list[tuple[float, float]]] = {}
    for x, y in base["dead_end_locations"]:
        grid.setdefault((int(x // cell), int(y // cell)), []).append((x, y))
    out = []
    for x, y in new["dead_end_locations"]:
        cx, cy = int(x // cell), int(y // cell)
        if not any(
            math.hypot(x - bx, y - by) <= tol
            for dx in (-1, 0, 1)
            for dy in (-1, 0, 1)
            for bx, by in grid.get((cx + dx, cy + dy), ())
        ):
            out.append((x, y))
    return out


# Road 1 (one lane) feeds road 2, whose lane -2 opens from width 0 to 3.5 m
# over its first laneSection (s 0..50.7, smoothstep cubic) and runs on in the
# second. Lane -1's right border is unmarked for lane change until the 60 %
# width point (s = 0.5671 * 50.7 = 28.75) and allows it from there, as
# roadnetwork_to_xodr.py writes an opening pocket. No length is a multiple of
# the 2 m census step: next(step) from the last waypoint of a lane that ends
# on a step multiple stays in that lane, and the census would miss the link.
_W, _L = 3.5, 50.7
_MARK = '<roadMark sOffset="{s}" type="{t}" weight="standard" color="standard" laneChange="{c}"/>'
_CENTRE = (
    '<center><lane id="0" type="none" level="false">'
    + _MARK.format(s=0.0, t="solid", c="none")
    + "</lane></center>"
)
SELFTEST_XODR = f"""<?xml version="1.0" standalone="yes"?>
<OpenDRIVE><header revMajor="1" revMinor="4" name="selftest"/>
  <road name="A" length="49.3" id="1" junction="-1">
    <link><successor elementType="road" elementId="2" contactPoint="start"/></link>
    <planView><geometry s="0.0" x="0.0" y="0.0" hdg="0.0" length="49.3"><line/></geometry></planView>
    <lanes><laneSection s="0.0">{_CENTRE}<right>
      <lane id="-1" type="driving" level="false"><link><successor id="-1"/></link>
        <width sOffset="0.0" a="{_W}" b="0.0" c="0.0" d="0.0"/>{_MARK.format(s=0.0, t="solid", c="none")}</lane>
    </right></laneSection></lanes>
  </road>
  <road name="B" length="100.9" id="2" junction="-1">
    <link><predecessor elementType="road" elementId="1" contactPoint="end"/></link>
    <planView><geometry s="0.0" x="49.3" y="0.0" hdg="0.0" length="100.9"><line/></geometry></planView>
    <lanes>
      <laneSection s="0.0">{_CENTRE}<right>
        <lane id="-1" type="driving" level="false"><link><predecessor id="-1"/><successor id="-1"/></link>
          <width sOffset="0.0" a="{_W}" b="0.0" c="0.0" d="0.0"/>
          {_MARK.format(s=0.0, t="broken", c="none")}{_MARK.format(s=28.75, t="broken", c="both")}</lane>
        <lane id="-2" type="driving" level="false"><link><successor id="-2"/></link>
          <width sOffset="0.0" a="0.0" b="0.0" c="{3 * _W / _L**2!r}" d="{-2 * _W / _L**3!r}"/>
          {_MARK.format(s=0.0, t="solid", c="none")}</lane>
      </right></laneSection>
      <laneSection s="{_L}">{_CENTRE}<right>
        <lane id="-1" type="driving" level="false"><link><predecessor id="-1"/></link>
          <width sOffset="0.0" a="{_W}" b="0.0" c="0.0" d="0.0"/>{_MARK.format(s=0.0, t="broken", c="both")}</lane>
        <lane id="-2" type="driving" level="false"><link><predecessor id="-2"/></link>
          <width sOffset="0.0" a="{_W}" b="0.0" c="0.0" d="0.0"/>{_MARK.format(s=0.0, t="solid", c="none")}</lane>
      </right></laneSection>
    </lanes>
  </road>
</OpenDRIVE>"""


def selftest() -> int:
    """Offline (carla.Map, no server): an opening pocket lane that a permitted
    lane change reaches is reachable; with lane change forbidden it is not."""
    fails = []
    pocket, start = (2, 0, -2), (1, 0, -1)
    topo = offline_topology(SELFTEST_XODR)
    if pocket in topo["_unreachable"]:
        fails.append(
            f"opening pocket lane {pocket} is reached by a permitted lane change "
            "but reported unreachable"
        )
    if topo["reached_by_lane_change"] != 1:
        fails.append(
            f"reached_by_lane_change {topo['reached_by_lane_change']}, expected 1"
        )
    if start not in topo["_unreachable"]:
        fails.append(
            f"road 1 lane -1 has no predecessor and must be unreachable: "
            f"{sorted(topo['_unreachable'])}"
        )
    closed = offline_topology(
        SELFTEST_XODR.replace('laneChange="both"', 'laneChange="none"')
    )
    if pocket not in closed["_unreachable"]:
        fails.append(f"with every lane change forbidden, {pocket} must be unreachable")
    if fails:
        print("SELFTEST FAILED")
        for f in fails:
            print("  -", f)
        return 1
    print(
        "selftest passed - opening pocket lane reached by its permitted lane change, "
        "and unreachable without it"
    )
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[1])
    ap.add_argument("xodr", nargs="?")
    ap.add_argument(
        "--selftest",
        action="store_true",
        help="offline check of the reachability census (needs the carla module, "
        "no server)",
    )
    ap.add_argument(
        "--offline",
        action="store_true",
        help="no server: build carla.Map in memory and print a topology census "
        "(dead ends, junction entries, lane-change waypoints)",
    )
    ap.add_argument(
        "--baseline",
        help="with --offline: a second .xodr to compare against; "
        "prints interior dead ends that exist only in `xodr`",
    )
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=2000)
    ap.add_argument("--vehicles", type=int, default=20)
    ap.add_argument("--ticks", type=int, default=150)
    ap.add_argument(
        "--no-osm-mode",
        dest="osm_mode",
        action="store_false",
        help="disable the traffic manager dead-end mitigation",
    )
    ap.add_argument(
        "--timeout",
        type=float,
        default=180.0,
        help="client timeout; generating a large world is slow",
    )
    args = ap.parse_args()
    if args.selftest:
        return selftest()
    if not args.xodr:
        ap.error("xodr is required")

    xodr = read_xodr(args.xodr)
    if args.offline:
        topo = offline_topology(xodr)
        offline_report(args.xodr, topo)
        if args.baseline:
            base = offline_topology(read_xodr(args.baseline))
            offline_report(args.baseline, base)
            fresh = new_dead_ends(base, topo)
            print(f"new interior dead ends vs baseline: {len(fresh)}")
            for x, y in fresh[:20]:
                print(f"  ({x:.1f}, {y:.1f})")
            return 1 if fresh else 0
        return 0
    print(f"OpenDRIVE: {args.xodr}  ({len(xodr) / 1e6:.1f} MB of XML)")

    client = carla.Client(args.host, args.port)
    client.set_timeout(args.timeout)
    print(
        f"CARLA server: {client.get_server_version()}  "
        f"(client {client.get_client_version()})"
    )

    # Mesh generation parameters. wall_height=0 keeps the invisible boundary
    # walls off so the city reads as open road rather than a bobsleigh run.
    params = carla.OpendriveGenerationParameters(
        vertex_distance=2.0,
        max_road_length=500.0,
        wall_height=0.0,
        additional_width=0.6,
        smooth_junctions=True,
        enable_mesh_visibility=True,
    )

    print("\ngenerating world from OpenDRIVE (this takes a while for a city)...")
    t0 = time.time()
    world = client.generate_opendrive_world(xodr, params)
    print(f"  world generated in {time.time() - t0:.1f}s")

    cmap = world.get_map()
    print(f"  map name: {cmap.name}")

    # --- the road network as CARLA sees it --------------------------------
    topo = cmap.get_topology()
    spawns = cmap.get_spawn_points()
    wps = cmap.generate_waypoints(5.0)
    junction_wps = [w for w in wps if w.is_junction]
    # A pair (a, b) with a outside a junction and b inside it is a lane that
    # can actually be driven INTO a junction. Zero of them, on a map that has
    # junctions, means every intersection is a wall.
    entries = sum(1 for a, b in topo if not a.is_junction and b.is_junction)
    print("\nroad network:")
    print(f"  topology segments : {len(topo):,}")
    print(f"  junction entries  : {entries:,}")
    print(f"  waypoints @5m     : {len(wps):,}  ({len(junction_wps):,} in junctions)")
    print(f"  spawn points      : {len(spawns):,}")

    if not spawns:
        print(
            "\nNo spawn points. CARLA parsed the file but found no drivable "
            "lanes - the network is geometrically present but not routable.",
            file=sys.stderr,
        )
        return 1

    reach = sorted(route_reach(cmap, spawns))
    far = sum(1 for d in reach if d >= 500.0)
    print(
        f"  route reach       : {far}/{len(reach)} random drives went 500 m "
        f"(median {reach[len(reach) // 2]:.0f} m)"
    )
    junctions_ok = entries > 0 or not junction_wps
    if not junctions_ok:
        print(
            "\nNo lane leads into any junction. Check that no <junction id> is "
            "also a <road id>: CARLA ignores elementType and treats such a link "
            "as a road link.",
            file=sys.stderr,
        )

    # --- test 1: can a vehicle physically drive the roads? ----------------
    # Done first and without the traffic manager, because the TM is the fragile
    # part on generated networks. If this passes, the geometry and collision
    # are sound regardless of what the TM does.
    settings = world.get_settings()
    # Capture BEFORE mutating. `settings` is one mutable object, so reading
    # these back after the two assignments returns True/0.05 - the values just
    # written - and the finally block then re-asserts synchronous mode instead
    # of undoing it, leaving every server this tool touches looking hung.
    was_sync = settings.synchronous_mode
    was_dt = settings.fixed_delta_seconds
    settings.synchronous_mode = True
    settings.fixed_delta_seconds = 0.05
    world.apply_settings(settings)
    tm = None
    try:
        bp_lib = world.get_blueprint_library()
        probe_bp = bp_lib.filter("vehicle.tesla.model3")[0]
        probe = None
        for sp in spawns[:40]:
            probe = world.try_spawn_actor(probe_bp, sp)
            if probe:
                break
        if probe:
            # Settle first: the spawn drop alone flings the car far enough to look
            # like driving, which produced a bogus 338 m reading earlier.
            for _ in range(20):
                world.tick()
            p0 = probe.get_location()
            ctrl = carla.VehicleControl(throttle=0.6, brake=0.0, hand_brake=False)
            for _ in range(120):
                probe.apply_control(ctrl)
                world.tick()
            p1 = probe.get_location()
            print("\nphysical drive test (no traffic manager):")
            print(f"  straight-line travel in 6.0 s: {p1.distance(p0):.1f} m")
            wp = cmap.get_waypoint(p1, project_to_road=True)
            if wp:
                print(
                    f"  still on a lane: road {wp.road_id} lane {wp.lane_id} "
                    f"({wp.lane_type}), {wp.transform.location.distance(p1):.2f} m off centre"
                )
            probe.destroy()

        # --- test 2: will the traffic manager route on it? --------------------
        tm = client.get_trafficmanager(8000)
        tm.set_synchronous_mode(True)
        # CARLA's docs warn that on generated networks "roads end abruptly at the
        # borders of the map [which] will cause the Traffic Manager to crash when
        # vehicles are not able to find the next waypoint". OSM mode makes the TM
        # despawn such vehicles instead of crashing.
        if args.osm_mode:
            tm.set_osm_mode(True)
            print("\n  traffic manager: OSM mode ON (despawn at dead ends)")

        car_bps = [
            b
            for b in bp_lib.filter("vehicle.*")
            if b.has_attribute("number_of_wheels")
            and int(b.get_attribute("number_of_wheels")) == 4
        ]

        random.seed(0)
        random.shuffle(spawns)
        actors = []
        for sp in spawns[: args.vehicles]:
            v = world.try_spawn_actor(random.choice(car_bps), sp)
            if v:
                v.set_autopilot(True, tm.get_port())
                actors.append(v)
        print("\ntraffic:")
        print(f"  spawned {len(actors)} vehicles on autopilot")

        if not actors:
            print(
                "  nothing spawned - spawn points exist but are unusable.",
                file=sys.stderr,
            )
            return 1

        # Measure SPEED, not displacement. CARLA reuses actor ids after a despawn,
        # so comparing a live actor against start[a.id] can silently diff a new
        # vehicle against a dead one's position - that produced a bogus 486 m
        # "mean travel" that implied 175 km/h.
        for _ in range(args.ticks):
            world.tick()

        speeds, alive, lost = [], 0, 0
        for a in actors:
            try:
                if not a.is_alive:
                    lost += 1
                    continue
                alive += 1
                v = a.get_velocity()
                speeds.append(3.6 * math.sqrt(v.x * v.x + v.y * v.y + v.z * v.z))
            except RuntimeError:
                lost += 1

        moving = sum(1 for x in speeds if x > 1.0)
        sim_s = args.ticks * settings.fixed_delta_seconds
        limit = None
        for a in actors:
            try:
                if a.is_alive:
                    limit = a.get_speed_limit()
                    break
            except RuntimeError:
                pass

        print(f"  after {sim_s:.1f}s of simulation:")
        print(f"    still alive   : {alive}/{len(actors)}   (despawned {lost})")
        print(f"    moving        : {moving}/{alive}")
        if speeds:
            speeds_sorted = sorted(speeds)
            print(
                f"    speed km/h    : min {min(speeds):.0f}  "
                f"median {speeds_sorted[len(speeds) // 2]:.0f}  max {max(speeds):.0f}"
            )
        if limit is not None:
            print(f"    speed limit   : {limit:.0f} km/h")

        for a in actors:
            try:
                if a.is_alive:
                    a.destroy()
            except RuntimeError:
                pass
    finally:
        # Restore on EVERY exit, including the `return 1` when nothing spawns
        # and any exception in between. A server left in synchronous mode with
        # no client ticking it looks completely hung to whoever connects next,
        # and the cause is three tools away from the symptom.
        try:
            if tm is not None:
                tm.set_synchronous_mode(False)
        except RuntimeError:
            pass
        settings.synchronous_mode = was_sync
        settings.fixed_delta_seconds = was_dt
        try:
            world.apply_settings(settings)
        except RuntimeError:
            pass

    # Survival over a few seconds is NOT enough on its own: a vehicle only dies
    # when its path reaches a dead end, so a short run passes a network whose
    # junctions cannot be entered at all. The topology check above is what
    # catches that.
    ok = alive >= len(actors) * 0.6 and moving >= max(1, alive // 2) and junctions_ok
    verdict = (
        "routes vehicles on the extracted network"
        if ok
        else "cannot enter any junction"
        if not junctions_ok
        else "could not drive most vehicles"
    )
    print(f"\nVERDICT: {'PASS' if ok else 'FAIL'} - the network {verdict}")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
