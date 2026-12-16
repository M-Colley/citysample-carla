#!/usr/bin/env python3
"""
zonegraph_to_roadnetwork.py - turn the raw ZoneGraph dump into the road network
that roadnetwork_to_xodr.py consumes.

Pipeline position:

    ExportZoneGraph commandlet  ->  zonegraph.json      (raw lanes + links + tags)
    THIS SCRIPT                 ->  roadnetwork.json    (roads + junctions)
    roadnetwork_to_xodr.py      ->  CitySample.xodr     (ASAM OpenDRIVE 1.4)

    python tools/zonegraph_to_roadnetwork.py zonegraph.json -o roadnetwork.json
    python tools/zonegraph_to_roadnetwork.py --selftest

Why the split: ZoneGraph is a LANE graph, OpenDRIVE wants ROADS carrying lane
sets. Reassembling roads is a judgement call that will need tuning against real
city data, and doing it in Python means iterating without a C++ rebuild.

The City Sample tags every lane, and those tags carry the semantics (read from
Config/DefaultPlugins.ini, [/Script/ZoneGraph.ZoneGraphSettings]):

    Vehicle          -> OpenDRIVE lane type "driving"
    Pedestrian       -> "sidewalk"
    Crosswalk        -> pedestrian crossing
    Intersection     -> the lane belongs to a junction, not a road
    Freeway          -> motorway (Trunk Road only marks the lanes long vehicles use)
    Freeway Onramp   -> "entry"
    Freeway Offramp  -> "exit"

Grouping rule: two lanes belong to the same road iff they are joined by an
Adjacent link. Outgoing/Incoming links are longitudinal (they connect one road
to the next) and must NOT merge roads - that distinction is the whole point.
"""

from __future__ import annotations

import argparse
import itertools
import json
import math
import sys
from collections import defaultdict

# Tag -> OpenDRIVE lane type. Order matters: first match wins.


def load_json_any(path: str):
    """Load JSON written by either Python or UE.

    UE's TJsonWriter<TCHAR> emits UTF-16LE with no BOM, so a plain utf-8 open
    fails on the very first byte. Sniff instead of assuming.
    """
    with open(path, "rb") as fh:
        raw = fh.read()
    for enc in ("utf-8-sig", "utf-16", "utf-16-le", "utf-16-be", "utf-8"):
        try:
            return json.loads(raw.decode(enc))
        except (UnicodeDecodeError, UnicodeError, json.JSONDecodeError):
            continue
    raise ValueError(f"could not decode {path} as JSON in any known encoding")


def corrected_lane_points(points: list[dict], offsets: dict, key: tuple) -> list[dict]:
    updated = [dict(point) for point in points]
    moved = set()
    for index, (dx, dy) in offsets.items():
        x, y, z = points[index]["pos"]
        position = [x + dx, y + dy, z]
        if position != points[index]["pos"]:
            moved.add(index)
            updated[index]["pos"] = position

    # Match the runtime override. Both endpoint tangents retain their authored values.
    affected = {
        neighbour
        for index in moved
        for neighbour in (index - 1, index + 1)
        if 0 < neighbour < len(points) - 1
    }
    for index in affected:
        delta = [
            end - start
            for start, end in zip(updated[index - 1]["pos"], updated[index + 1]["pos"])
        ]
        length = math.hypot(*delta)
        if length <= 0.01:
            raise ValueError(
                f"degenerate corrected tangent for lane {key!r}, point {index}"
            )
        updated[index]["tangent"] = [component / length for component in delta]
    progression = 0.0
    updated[0]["s"] = progression
    for previous, point in itertools.pairwise(updated):
        distance = math.dist(previous["pos"], point["pos"])
        if distance <= 0.01:
            raise ValueError(f"degenerate corrected segment for lane {key!r}")
        progression += distance
        point["s"] = progression
    return updated


def validate_crosswalk_waypoints(lane: dict, correction: dict, key: tuple) -> None:
    points = lane["points"]
    endpoints = correction["endpoints"]
    waypoints = correction["waypoints"]
    if (
        len(points) != 2
        or len(endpoints) != 2
        or "points" in correction
        or not waypoints
        or not {"Pedestrian", "Crosswalk"}.issubset(lane["tags"])
    ):
        raise ValueError(f"invalid waypoint correction for two point crosswalk {key!r}")
    for position in [*endpoints, *waypoints]:
        if len(position) != 3 or not all(
            type(value) in (int, float) and math.isfinite(value) for value in position
        ):
            raise ValueError(f"invalid waypoint coordinates for lane {key!r}")
    start, end = [point["pos"] for point in points]
    if math.dist(start, endpoints[0]) > 0.01 or math.dist(end, endpoints[1]) > 0.01:
        raise ValueError(f"stale endpoints for lane {key!r}")
    positions = [start, *waypoints, end]
    if any(
        math.dist(first, second) <= 0.01
        for spacing in (1, 2)
        for first, second in zip(positions, positions[spacing:])
    ):
        raise ValueError(f"degenerate crossing segment or tangent for lane {key!r}")


def validate_crosswalk_nodes(lanes, crosswalks, nodes) -> None:
    seen = set()
    for node in nodes:
        actor = node["actor"]
        expected = node["expected"]
        offset = node["offset"]
        if (
            len(expected) != 3
            or len(offset) != 2
            or not all(
                type(value) in (int, float) and math.isfinite(value)
                for value in [*expected, *offset]
            )
        ):
            raise ValueError(f"invalid shared endpoint coordinates for {actor!r}")
        anchored = False
        for key, lane in lanes.items():
            if key[0] != actor:
                continue
            for slot, link_type, other_slot in (
                (0, "Incoming", -1),
                (-1, "Outgoing", 0),
            ):
                if math.dist(lane["points"][slot]["pos"], expected) > 0.01:
                    continue
                if "Pedestrian" not in lane["tags"] or (key, slot) in seen:
                    raise ValueError(f"invalid or repeated shared endpoint for {key!r}")
                for link in lane.get("links", []):
                    if link["type"] == link_type:
                        other = lanes[(actor, link["dest"])]
                        if (
                            math.dist(other["points"][other_slot]["pos"], expected)
                            > 0.01
                        ):
                            raise ValueError(
                                f"linked lane endpoints differ for {key!r}"
                            )
                seen.add((key, slot))
                anchored |= key in crosswalks
        if not anchored:
            raise ValueError(
                f"shared endpoint has no corrected crosswalk for {actor!r}"
            )


def apply_lane_corrections(doc: dict, corrections: dict) -> None:
    """Apply local ZoneGraph offsets before building the OpenDRIVE graph."""
    level = doc.get("map", "").rsplit("/", 1)[-1].split(".", 1)[0]
    if not level or corrections.get("map") != level:
        raise ValueError(f"lane corrections target a different map than {level!r}")
    lanes = {
        (graph["actor"], lane["index"]): lane
        for graph in doc["zone_graphs"]
        for lane in graph["lanes"]
    }
    updates = {}
    seen = set()
    crosswalks = set()
    for correction in corrections["lanes"]:
        key = (correction["actor"], correction["index"])
        if type(key[1]) is not int or key not in lanes or key in seen:
            raise ValueError(f"missing or repeated lane {key!r}")
        seen.add(key)
        if "waypoints" in correction:
            # These waypoints steer Mass pedestrians. The OpenDRIVE crosswalk
            # object continues to represent the authored road marking.
            validate_crosswalk_waypoints(lanes[key], correction, key)
            crosswalks.add(key)
            continue
        if "endpoints" in correction or not correction["points"]:
            raise ValueError(f"invalid point offset correction for lane {key!r}")
        points = lanes[key]["points"]
        offsets = {}
        for edit in correction["points"]:
            index = edit["index"]
            if (
                type(index) is not int
                or not 0 < index < len(points) - 1
                or index in offsets
            ):
                raise ValueError(
                    f"invalid or repeated interior point {index!r} for lane {key!r}"
                )
            expected = edit["expected"]
            offset = edit["offset"]
            pos = points[index]["pos"]
            if len(expected) != 3 or not math.isfinite(math.dist(pos, expected)):
                raise ValueError(
                    f"invalid expected position for lane {key!r}, point {index}"
                )
            if math.dist(pos, expected) > 0.01:
                raise ValueError(f"stale position for lane {key!r}, point {index}")
            if len(offset) != 2 or not all(math.isfinite(value) for value in offset):
                raise ValueError(f"invalid offset for lane {key!r}, point {index}")
            offsets[index] = offset
        if offsets:
            updates[key] = corrected_lane_points(points, offsets, key)

    validate_crosswalk_nodes(lanes, crosswalks, corrections.get("nodes", []))
    for key, points in updates.items():
        lanes[key]["points"] = points
        lanes[key]["_explicit_override"] = True
    for key in crosswalks:
        lanes[key]["_explicit_override"] = True


LANE_TYPE_BY_TAG = [
    ("Crosswalk", "sidewalk"),
    ("Pedestrian", "sidewalk"),
    ("Freeway Onramp", "entry"),
    ("Freeway Offramp", "exit"),
    ("Vehicle", "driving"),
]


def explicit_lane_type(tags: list[str]) -> str | None:
    for tag, odr in LANE_TYPE_BY_TAG:
        if tag in tags:
            return odr
    return None


def lane_type(tags: list[str]) -> str:
    return explicit_lane_type(tags) or "driving"


def road_type_name(tags: list[str]) -> str:
    return "motorway" if "Freeway" in tags else "town"


# Speed limit of each road class (km/h). CARLA shows US mph plates; every class
# sits within 1.4 mph of one: 30 -> 20, 40 -> 25, 50 -> 30, 80 -> 50 mph. A
# 60 km/h (37 mph) ramp showed 30. Mass freeway traffic was measured at up to
# 79 km/h.
ROAD_CLASS_SPEED_KMH = {
    "freeway": 80.0,
    "ramp": 50.0,
    "city3": 50.0,
    "city2": 40.0,
    "city": 30.0,
}


def road_class(tags: list[str]) -> str:
    """Functional class of a lane from Epic's ZoneGraph tags (`Freeway`,
    `Freeway Onramp` / `Offramp`, or `City` with `Vehicle Density 0..3`).
    Lanes share a road only within one class; the class also fixes the road
    type (motorway for freeway and ramp lanes) and the speed limit. `Trunk
    Road` is MassTraffic's lane-use flag for long vehicles
    (bRestrictedToTrunkLanesOnly), not a speed class, so it is ignored."""
    if "Freeway" in tags:
        if "Freeway Onramp" in tags or "Freeway Offramp" in tags:
            return "ramp"
        return "freeway"
    if "Vehicle Density 3" in tags:
        return "city3"
    if "Vehicle Density 2" in tags:
        return "city2"
    return "city"


def road_speed_kmh(tags: list[str]) -> float:
    """Road-class speed limit (km/h) derived from Epic's ZoneGraph tags.

    City Sample carries no 3D speed-limit sign props, but every ZoneGraph lane
    declares its functional class (road_class). Values are multiples of 10 km/h
    matching CARLA's `SpeedLimitModels` (`30..120`); ROAD_CLASS_SPEED_KMH lists
    the US plate each one shows.
    """
    return ROAD_CLASS_SPEED_KMH[road_class(tags)]


def resolve_lane_types(lanes: list[dict]) -> dict[int, str]:
    """Resolve OpenDRIVE lane type for every lane, propagating across links when
    Epic left a ZoneGraph shape's tags blank (17 1 m sidewalk lanes in
    Big_City_LVL carry tags=[] while linking only to Pedestrian/Crosswalk lanes)."""
    by_idx = {ln["index"]: ln for ln in lanes}
    resolved: dict[int, str] = {}
    queue: list[int] = []
    for ln in lanes:
        lt = explicit_lane_type(ln.get("tags", []))
        if lt is not None:
            resolved[ln["index"]] = lt
            queue.append(ln["index"])

    adj: dict[int, list[int]] = defaultdict(list)
    for ln in lanes:
        u = ln["index"]
        for lk in ln.get("links", []):
            v = lk.get("dest")
            if v in by_idx:
                adj[u].append(v)
                adj[v].append(u)

    head = 0
    while head < len(queue):
        u = queue[head]
        head += 1
        for v in adj.get(u, ()):
            if v not in resolved:
                resolved[v] = resolved[u]
                queue.append(v)

    for ln in lanes:
        if ln["index"] not in resolved:
            resolved[ln["index"]] = "driving"
    return resolved


class UnionFind:
    def __init__(self, n: int):
        self.p = list(range(n))

    def find(self, a: int) -> int:
        while self.p[a] != a:
            self.p[a] = self.p[self.p[a]]
            a = self.p[a]
        return a

    def union(self, a: int, b: int) -> None:
        ra, rb = self.find(a), self.find(b)
        if ra != rb:
            self.p[rb] = ra


def group_lanes(lanes: list[dict]) -> list[list[int]]:
    """Adjacent links define same-road membership. Longitudinal links do not."""
    idx_of = {ln["index"]: i for i, ln in enumerate(lanes)}
    uf = UnionFind(len(lanes))
    for i, ln in enumerate(lanes):
        for lk in ln.get("links", []):
            if lk.get("type") != "Adjacent":
                continue
            j = idx_of.get(lk.get("dest"))
            if j is not None:
                uf.union(i, j)
    groups: dict[int, list[int]] = defaultdict(list)
    for i in range(len(lanes)):
        groups[uf.find(i)].append(i)
    return list(groups.values())


def polyline_length(points: list[dict]) -> float:
    total = 0.0
    for a, b in zip(points, points[1:]):
        pa, pb = a["pos"], b["pos"]
        total += math.dist(pa, pb)
    return total


def _clone_lane_with_points(lane: dict, points: list[dict]) -> dict:
    out = dict(lane)
    out["points"] = points
    return out


def _recompute_lane_points(pts: list[dict]) -> list[dict]:
    """Recompute tangents and cumulative s along a lane's point list."""
    n = len(pts)
    if n < 2:
        return pts
    out: list[dict] = []
    s = 0.0
    for i, pt in enumerate(pts):
        pos = list(pt["pos"])
        if i > 0:
            s += math.dist(out[-1]["pos"], pos)
        if i == 0:
            dx = pts[1]["pos"][0] - pos[0]
            dy = pts[1]["pos"][1] - pos[1]
            dz = pts[1]["pos"][2] - pos[2]
        elif i == n - 1:
            dx = pos[0] - pts[n - 2]["pos"][0]
            dy = pos[1] - pts[n - 2]["pos"][1]
            dz = pos[2] - pts[n - 2]["pos"][2]
        else:
            dx = pts[i + 1]["pos"][0] - pts[i - 1]["pos"][0]
            dy = pts[i + 1]["pos"][1] - pts[i - 1]["pos"][1]
            dz = pts[i + 1]["pos"][2] - pts[i - 1]["pos"][2]
        norm = math.sqrt(dx * dx + dy * dy + dz * dz)
        tan = [dx / norm, dy / norm, dz / norm] if norm > 1e-9 else list(pt.get("tangent", [1.0, 0.0, 0.0]))
        entry = dict(pt)
        entry["pos"] = pos
        entry["tangent"] = tan
        entry["s"] = s
        out.append(entry)
    return out


def repair_ramp_crosswalks(
    lanes: list[dict], stats: dict | None = None
) -> list[dict]:
    """Shift ZoneGraph pedestrian crosswalk lanes across street-level freeway
    ramps forward into the painted crosswalk so pedestrians clear protruding
    concrete ramp side-barriers, keeping linked corner lanes joined."""
    by_idx = {ln["index"]: ln for ln in lanes}
    replaced: dict[int, dict] = {}

    def get_ln(idx: int) -> dict:
        return replaced.get(idx, by_idx[idx])

    ramp_tags = ("Freeway Onramp", "Freeway Offramp")
    mouths: list[dict] = []

    for ln in lanes:
        tags = ln.get("tags", [])
        if not any(t in tags for t in ramp_tags):
            continue
        pts = ln.get("points", [])
        if len(pts) < 2:
            continue
        for is_end in (True, False):
            wanted = "Outgoing" if is_end else "Incoming"
            links_to_inter = False
            for lk in ln.get("links", []):
                if lk.get("type") == wanted and lk.get("dest") in by_idx:
                    dtags = by_idx[lk["dest"]].get("tags", [])
                    if "Vehicle" in dtags and "Intersection" in dtags:
                        links_to_inter = True
                        break
            if not links_to_inter:
                continue
            pt_i = len(pts) - 1 if is_end else 0
            pos = pts[pt_i]["pos"]
            tx, ty = _unit_planar_tangent(pts, pt_i)
            if not is_end:
                tx, ty = -tx, -ty
            if abs(tx) < 1e-9 and abs(ty) < 1e-9:
                continue
            merged = False
            for m in mouths:
                if (
                    m["zone"] == ln.get("zone_index")
                    and (m["dx"] * tx + m["dy"] * ty) > 0.85
                    and math.hypot(pos[0] - m["ax"], pos[1] - m["ay"]) < 1500.0
                    and abs(pos[2] - m["az"]) < 250.0
                ):
                    rx, ry = pos[0] - m["ax"], pos[1] - m["ay"]
                    along = rx * m["dx"] + ry * m["dy"]
                    lat = rx * (-m["dy"]) + ry * m["dx"]
                    m["max_along"] = max(m["max_along"], along)
                    m["lat_min"] = min(m["lat_min"], lat)
                    m["lat_max"] = max(m["lat_max"], lat)
                    merged = True
                    break
            if not merged:
                mouths.append(
                    {
                        "ax": float(pos[0]),
                        "ay": float(pos[1]),
                        "az": float(pos[2]),
                        "dx": tx,
                        "dy": ty,
                        "lat_min": 0.0,
                        "lat_max": 0.0,
                        "max_along": 0.0,
                        "zone": ln.get("zone_index"),
                    }
                )

    if not mouths:
        return lanes

    for m in mouths:
        m["ax"] += m["dx"] * m["max_along"]
        m["ay"] += m["dy"] * m["max_along"]
        m["max_along"] = 0.0

    ramp_side_cm = 150.0
    inter_side_cm = 250.0
    shifted_cws: set[int] = set()
    adjusted_corners: set[int] = set()

    def shift_corner(nb_idx: int, is_start: bool, new_pos: list[float]) -> None:
        if nb_idx not in by_idx:
            return
        nb = get_ln(nb_idx)
        npts = nb.get("points", [])
        if len(npts) < 2:
            return
        target_i = 0 if is_start else len(npts) - 1
        old_pos = npts[target_i]["pos"]
        dx = new_pos[0] - old_pos[0]
        dy = new_pos[1] - old_pos[1]
        dz = new_pos[2] - old_pos[2]
        if dx * dx + dy * dy + dz * dz < 1.0:
            return
        progs = [0.0]
        for i in range(1, len(npts)):
            progs.append(progs[-1] + math.dist(npts[i - 1]["pos"], npts[i]["pos"]))
        total = max(1.0, progs[-1])
        updated = []
        for i, pt in enumerate(npts):
            frac = progs[i] / total
            w = (1.0 - frac) if is_start else frac
            p = pt["pos"]
            e = dict(pt)
            e["pos"] = [p[0] + dx * w, p[1] + dy * w, p[2] + dz * w]
            updated.append(e)
        updated[target_i]["pos"] = list(new_pos)
        replaced[nb_idx] = _clone_lane_with_points(nb, _recompute_lane_points(updated))
        adjusted_corners.add(nb_idx)

    for m in mouths:
        ax, ay, az = m["ax"], m["ay"], m["az"]
        odx, ody = m["dx"], m["dy"]
        rx, ry = -ody, odx
        for ln in lanes:
            lid = ln["index"]
            if lid in shifted_cws or ln.get("_explicit_override"):
                continue
            tags = ln.get("tags", [])
            if "Pedestrian" not in tags or "Crosswalk" not in tags:
                continue
            pts = ln.get("points", [])
            if len(pts) < 2:
                continue
            p0, p1 = pts[0]["pos"], pts[-1]["pos"]
            mid = [(p0[0] + p1[0]) * 0.5, (p0[1] + p1[1]) * 0.5, (p0[2] + p1[2]) * 0.5]
            if abs(mid[2] - az) > 250.0:
                continue
            cdx, cdy = p1[0] - p0[0], p1[1] - p0[1]
            cl = math.hypot(cdx, cdy)
            if cl < 1e-6 or abs((cdx * odx + cdy * ody) / cl) > 0.5:
                continue
            mid_along = (mid[0] - ax) * odx + (mid[1] - ay) * ody
            lat0 = (p0[0] - ax) * rx + (p0[1] - ay) * ry
            lat1 = (p1[0] - ax) * rx + (p1[1] - ay) * ry
            if (
                mid_along < -400.0
                or mid_along > 600.0
                or max(lat0, lat1) < m["lat_min"] - 400.0
                or min(lat0, lat1) > m["lat_max"] + 400.0
            ):
                continue

            partner_idx: int | None = None
            for lk in ln.get("links", []):
                if (
                    lk.get("type") == "Adjacent"
                    and "OppositeDirection" in lk.get("flags", [])
                    and lk.get("dest") in by_idx
                ):
                    ptn = by_idx[lk["dest"]]
                    if "Crosswalk" in ptn.get("tags", []) and len(ptn.get("points", [])) >= 2:
                        partner_idx = lk["dest"]
                        break

            def mean_along(idx: int) -> float:
                lpts = get_ln(idx)["points"]
                a, b = lpts[0]["pos"], lpts[-1]["pos"]
                return ((a[0] + b[0]) * 0.5 - ax) * odx + ((a[1] + b[1]) * 0.5 - ay) * ody

            if partner_idx is not None and partner_idx not in shifted_cws:
                if mean_along(lid) <= mean_along(partner_idx):
                    targets = [(lid, ramp_side_cm), (partner_idx, inter_side_cm)]
                else:
                    targets = [(partner_idx, ramp_side_cm), (lid, inter_side_cm)]
            else:
                targets = [(lid, ramp_side_cm)]

            for cw_idx, target_along in targets:
                cw = get_ln(cw_idx)
                moved = False
                new_pts = []
                for pt in cw["points"]:
                    p = list(pt["pos"])
                    along = (p[0] - ax) * odx + (p[1] - ay) * ody
                    if along < target_along:
                        delta = target_along - along
                        p[0] += odx * delta
                        p[1] += ody * delta
                        moved = True
                    e = dict(pt)
                    e["pos"] = p
                    new_pts.append(e)
                if not moved:
                    continue
                new_pts = _recompute_lane_points(new_pts)
                replaced[cw_idx] = _clone_lane_with_points(cw, new_pts)
                shifted_cws.add(cw_idx)
                new_start = new_pts[0]["pos"]
                new_end = new_pts[-1]["pos"]
                for lk in cw.get("links", []):
                    if lk.get("type") == "Incoming":
                        shift_corner(lk["dest"], False, new_start)
                    elif lk.get("type") == "Outgoing":
                        shift_corner(lk["dest"], True, new_end)

    if stats is not None and shifted_cws:
        stats["ramp_crosswalks_shifted"] += len(shifted_cws)
        stats["ramp_corner_lanes_adjusted"] += len(adjusted_corners)

    if not replaced:
        return lanes
    return [replaced.get(ln["index"], ln) for ln in lanes]


def repair_median_turns(
    lanes: list[dict], stats: dict | None = None
) -> list[dict]:
    """Reshape ZoneGraph vehicle intersection turns flanking divided-road raised
    medians so OpenDRIVE junction lanes stay straight past the +4.5 m median
    nose before curving toward the median side."""
    by_zone: dict[int, list[dict]] = defaultdict(list)
    for ln in lanes:
        tags = ln.get("tags", [])
        if (
            "Vehicle" in tags
            and "Intersection" not in tags
            and "Pedestrian" not in tags
            and len(ln.get("points", [])) >= 2
        ):
            by_zone[ln.get("zone_index", -1)].append(ln)

    inner_leaving: dict[int, tuple[float, float]] = {}
    inner_entering: dict[int, tuple[float, float]] = {}

    for zidx, zlns in by_zone.items():
        if zidx < 0 or len(zlns) < 2:
            continue
        dirs: list[tuple[dict, tuple[float, float]]] = []
        for ln in zlns:
            p0, p1 = ln["points"][0]["pos"], ln["points"][-1]["pos"]
            dx, dy = p1[0] - p0[0], p1[1] - p0[1]
            norm = math.hypot(dx, dy)
            if norm > 1e-3:
                dirs.append((ln, (dx / norm, dy / norm)))
        if len(dirs) < 2:
            continue
        d0 = dirs[0][1]
        grp_a = [ln for ln, d in dirs if d[0] * d0[0] + d[1] * d0[1] > 0.5]
        grp_b = [ln for ln, d in dirs if d[0] * d0[0] + d[1] * d0[1] < -0.5]
        if not grp_a or not grp_b:
            continue
        for out_lns, in_lns in ((grp_a, grp_b), (grp_b, grp_a)):
            best: tuple[float, dict, dict] | None = None
            for a in out_lns:
                pa = a["points"][0]["pos"]
                for b in in_lns:
                    pb = b["points"][-1]["pos"]
                    d = math.hypot(pa[0] - pb[0], pa[1] - pb[1])
                    if best is None or d < best[0]:
                        best = (d, a, b)
            if best is None or best[0] < 450.0:
                continue
            _, a_ln, b_ln = best
            pa, pb = a_ln["points"][0]["pos"], b_ln["points"][-1]["pos"]
            mid = ((pa[0] + pb[0]) * 0.5, (pa[1] + pb[1]) * 0.5)
            inner_entering[a_ln["index"]] = mid
            inner_leaving[b_ln["index"]] = mid

    if not inner_leaving and not inner_entering:
        return lanes

    lead_cm = 520.0
    replaced: dict[int, dict] = {}

    for ln in lanes:
        if ln.get("_explicit_override"):
            continue
        tags = ln.get("tags", [])
        if "Vehicle" not in tags or "Intersection" not in tags:
            continue
        pts = ln.get("points", [])
        if len(pts) < 2:
            continue
        in_id = next((lk["dest"] for lk in ln.get("links", []) if lk.get("type") == "Incoming"), None)
        out_id = next((lk["dest"] for lk in ln.get("links", []) if lk.get("type") == "Outgoing"), None)
        if in_id is None or out_id is None:
            continue

        p0 = pts[0]["pos"]
        p1 = pts[-1]["pos"]
        orig_t0 = list(pts[0].get("tangent", [1.0, 0.0, 0.0]))
        orig_t1 = list(pts[-1].get("tangent", [1.0, 0.0, 0.0]))
        u0 = _unit_planar_tangent(pts, 0)
        u1 = _unit_planar_tangent(pts, len(pts) - 1)
        if u0[0] * u1[0] + u0[1] * u1[1] > 0.70:
            continue

        need_start = False
        if in_id in inner_leaving:
            mx, my = inner_leaving[in_id]
            px, py = -u0[1], u0[0]
            if ((mx - p0[0]) * px + (my - p0[1]) * py) * ((p1[0] - p0[0]) * px + (p1[1] - p0[1]) * py) > 0.0:
                need_start = True

        need_end = False
        if out_id in inner_entering:
            mx, my = inner_entering[out_id]
            px, py = -u1[1], u1[0]
            if ((mx - p1[0]) * px + (my - p1[1]) * py) * ((p0[0] - p1[0]) * px + (p0[1] - p1[1]) * py) > 0.0:
                need_end = True

        if not need_start and not need_end:
            continue

        chord = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
        ls = lead_cm if need_start else 0.0
        le = lead_cm if need_end else 0.0
        det = u0[0] * (-u1[1]) - u0[1] * (-u1[0])
        if abs(det) > 0.15:
            rx, ry = p1[0] - p0[0], p1[1] - p0[1]
            a_ray = (rx * (-u1[1]) - ry * (-u1[0])) / det
            b_ray = (u0[0] * ry - u0[1] * rx) / det
            if a_ray > 0.0 and b_ray > 0.0:
                ls = min(ls, max(0.0, a_ray * 0.58))
                le = min(le, max(0.0, b_ray * 0.58))
        else:
            ls = min(ls, chord * 0.30)
            le = min(le, chord * 0.30)

        if ls < 50.0 and le < 50.0:
            continue

        a_pt = [p0[0] + u0[0] * ls, p0[1] + u0[1] * ls, p0[2]]
        b_pt = [p1[0] - u1[0] * le, p1[1] - u1[1] * le, p1[2]]
        ab_dist = math.hypot(b_pt[0] - a_pt[0], b_pt[1] - a_pt[1])
        if ab_dist < 100.0:
            continue

        h0 = ab_dist * 0.45
        h1 = ab_dist * 0.45
        if abs(det) > 0.15:
            rx, ry = b_pt[0] - a_pt[0], b_pt[1] - a_pt[1]
            aa = (rx * (-u1[1]) - ry * (-u1[0])) / det
            bb = (u0[0] * ry - u0[1] * rx) / det
            if aa > 50.0 and bb > 50.0:
                h0 = min(aa * 0.65, ab_dist * 0.55)
                h1 = min(bb * 0.65, ab_dist * 0.55)

        c0 = [a_pt[0] + u0[0] * h0, a_pt[1] + u0[1] * h0, (2.0 * a_pt[2] + b_pt[2]) / 3.0]
        c1 = [b_pt[0] - u1[0] * h1, b_pt[1] - u1[1] * h1, (a_pt[2] + 2.0 * b_pt[2]) / 3.0]

        dense: list[tuple[list[float], list[float]]] = []
        if ls > 1.0:
            for k in range(10):
                f = k / 10.0
                dense.append(([p0[0] + u0[0] * ls * f, p0[1] + u0[1] * ls * f, p0[2]], [u0[0], u0[1], 0.0]))
        for k in range(41):
            u = k / 40.0
            mu = 1.0 - u
            pt = [
                mu**3 * a_pt[c] + 3 * mu**2 * u * c0[c] + 3 * mu * u**2 * c1[c] + u**3 * b_pt[c]
                for c in range(3)
            ]
            dtan = [
                3 * mu**2 * (c0[c] - a_pt[c]) + 6 * mu * u * (c1[c] - c0[c]) + 3 * u**2 * (b_pt[c] - c1[c])
                for c in range(3)
            ]
            tl = math.hypot(dtan[0], dtan[1])
            tan = [dtan[0] / tl, dtan[1] / tl, 0.0] if tl > 1e-9 else ([u0[0], u0[1], 0.0] if k == 0 else [u1[0], u1[1], 0.0])
            dense.append((pt, tan))
        if le > 1.0:
            for k in range(1, 11):
                f = k / 10.0
                dense.append(([b_pt[0] + u1[0] * le * f, b_pt[1] + u1[1] * le * f, p1[2]], [u1[0], u1[1], 0.0]))

        ds = [0.0]
        for i in range(1, len(dense)):
            ds.append(ds[-1] + math.hypot(dense[i][0][0] - dense[i - 1][0][0], dense[i][0][1] - dense[i - 1][0][1]))
        total = ds[-1]
        if total < 100.0:
            continue

        target_n = max(len(pts), 6)
        stations = [0.0]
        if ls > 1.0 and le > 1.0 and target_n >= 4:
            stations.append(ls)
            mid_n = target_n - 4
            for j in range(1, mid_n + 1):
                stations.append(ls + (total - ls - le) * j / (mid_n + 1))
            stations.append(total - le)
        elif ls > 1.0 and target_n >= 3:
            stations.append(ls)
            mid_n = target_n - 3
            for j in range(1, mid_n + 1):
                stations.append(ls + (total - ls) * j / (mid_n + 1))
        elif le > 1.0 and target_n >= 3:
            mid_n = target_n - 3
            for j in range(1, mid_n + 1):
                stations.append((total - le) * j / (mid_n + 1))
            stations.append(total - le)
        else:
            for j in range(1, target_n - 1):
                stations.append(total * j / (target_n - 1))
        stations.append(total)

        up0 = list(pts[0].get("up", [0.0, 0.0, 1.0]))
        up1 = list(pts[-1].get("up", [0.0, 0.0, 1.0]))
        new_pts: list[dict] = []
        for st in stations:
            lo = 0
            for i in range(len(ds) - 1):
                lo = i
                if ds[i + 1] >= st - 1e-4:
                    break
            hi = min(lo + 1, len(ds) - 1)
            seg = ds[hi] - ds[lo]
            alpha = max(0.0, min(1.0, (st - ds[lo]) / seg)) if seg > 1e-6 else 0.0
            frac = max(0.0, min(1.0, st / total))
            pos = [dense[lo][0][c] + alpha * (dense[hi][0][c] - dense[lo][0][c]) for c in range(3)]
            pos[2] = p0[2] + (p1[2] - p0[2]) * frac
            tan = [dense[lo][1][c] + alpha * (dense[hi][1][c] - dense[lo][1][c]) for c in range(3)]
            tl = math.hypot(tan[0], tan[1])
            if tl > 1e-9:
                tan = [tan[0] / tl, tan[1] / tl, 0.0]
            up = [up0[c] + (up1[c] - up0[c]) * frac for c in range(3)]
            ul = math.sqrt(up[0] * up[0] + up[1] * up[1] + up[2] * up[2])
            if ul > 1e-9:
                up = [up[0] / ul, up[1] / ul, up[2] / ul]
            new_pts.append({"pos": pos, "tangent": tan, "up": up, "s": st})

        new_pts[0]["pos"] = list(p0)
        new_pts[0]["tangent"] = orig_t0
        new_pts[0]["up"] = up0
        new_pts[-1]["pos"] = list(p1)
        new_pts[-1]["tangent"] = orig_t1
        new_pts[-1]["up"] = up1
        # Recompute cumulative 3D s
        run_s = 0.0
        new_pts[0]["s"] = 0.0
        for i in range(1, len(new_pts)):
            run_s += math.dist(new_pts[i - 1]["pos"], new_pts[i]["pos"])
            new_pts[i]["s"] = run_s

        replaced[ln["index"]] = _clone_lane_with_points(ln, new_pts)

    if stats is not None and replaced:
        stats["median_turns_reshaped"] += len(replaced)

    if not replaced:
        return lanes
    return [replaced.get(ln["index"], ln) for ln in lanes]


def extract_crosswalks(lanes: list) -> list:
    """Crosswalk-tagged lanes, as centre segments in UNREAL centimetres.

    A Crosswalk lane in the City Sample ZoneGraph is the pedestrian's path
    ACROSS the carriageway: exactly two points, 1 m wide, 14-34 m long. That is
    the crossing centreline, so the OpenDRIVE object is built by giving it a
    painted width perpendicular to it - see roadnetwork_to_xodr.emit_crosswalks.

    Kept in UE cm like everything else here; the single cm->m and y-negation
    conversion happens in one place downstream.
    """
    out = []
    for lane in lanes:
        tags = lane.get("tags", [])
        if "Crosswalk" not in tags:
            continue
        pts = lane.get("points", [])
        if len(pts) < 2:
            continue
        a, b = pts[0]["pos"], pts[-1]["pos"]
        out.append(
            {
                "a_cm": [a[0], a[1], a[2]],
                "b_cm": [b[0], b[1], b[2]],
                "path_width_cm": lane.get("width_cm", 100.0),
            }
        )
    return out


def _unit_planar_tangent(pts: list[dict], i: int) -> tuple[float, float]:
    """Unit XY tangent in Unreal space at vertex `i`."""
    t = pts[i].get("tangent")
    if t and (abs(t[0]) > 1e-9 or abs(t[1]) > 1e-9):
        tx, ty = float(t[0]), float(t[1])
    else:
        pa = pts[max(i - 1, 0)]["pos"]
        pb = pts[min(i + 1, len(pts) - 1)]["pos"]
        tx, ty = float(pb[0] - pa[0]), float(pb[1] - pa[1])
    n = math.hypot(tx, ty)
    return (tx / n, ty / n) if n > 1e-9 else (1.0, 0.0)


# Grouping tolerances: a lane joins its left neighbour's road when, along the
# whole of both polylines, its centre stays within PARALLEL_LAT_TOL_CM of the
# offset the OpenDRIVE road gives it, its height within PARALLEL_Z_TOL_CM
# (crossfall), both start and end within PARALLEL_END_TOL_CM of each other
# along the road, and the headings within 4 degrees. The lanes are compared at
# stations (every vertex and segment midpoint of either polyline, projected on
# the other), so neighbours that ZoneGraph samples with different vertices
# still group.
PARALLEL_LAT_TOL_CM = 25.0
PARALLEL_Z_TOL_CM = 35.0
PARALLEL_END_TOL_CM = 25.0
PARALLEL_COS_MIN = math.cos(math.radians(4.0))


def _xyz(lane: dict) -> list[tuple[float, float, float]]:
    return [
        (float(p["pos"][0]), float(p["pos"][1]), float(p["pos"][2]))
        for p in lane["points"]
    ]


def _project_xyz(
    poly: list[tuple[float, float, float]], px: float, py: float
) -> tuple[float, float, int, float] | None:
    """(t, z, i, f) at the point of `poly` closest to (px, py): lateral offset
    (perpendicular component, positive to the RIGHT of travel in left-handed
    Unreal), the polyline's height there, and the segment i and fraction f."""
    best = None
    for i in range(len(poly) - 1):
        x0, y0, z0 = poly[i]
        x1, y1, z1 = poly[i + 1]
        dx, dy = x1 - x0, y1 - y0
        ll = dx * dx + dy * dy
        if ll < 1e-9:
            continue
        f = max(0.0, min(1.0, ((px - x0) * dx + (py - y0) * dy) / ll))
        qx, qy = x0 + f * dx, y0 + f * dy
        d2 = (px - qx) ** 2 + (py - qy) ** 2
        if best is None or d2 < best[0]:
            n = math.sqrt(ll)
            best = (
                d2,
                ((px - qx) * (-dy) + (py - qy) * dx) / n,
                z0 + f * (z1 - z0),
                i,
                f,
            )
    return best[1:] if best else None


def _stations(poly: list[tuple[float, float, float]]):
    """(x, y, z, k) at every vertex (k = its index) and segment midpoint
    (k = None) of `poly`."""
    for i in range(len(poly) - 1):
        (x0, y0, z0), (x1, y1, z1) = poly[i], poly[i + 1]
        yield x0, y0, z0, i
        yield 0.5 * (x0 + x1), 0.5 * (y0 + y1), 0.5 * (z0 + z1), None
    if poly:
        yield (*poly[-1], len(poly) - 1)


def _parallel_errors(
    lane_by_idx: dict[int, dict], chain: list[int]
) -> tuple[float, float, float, float]:
    """Worst (lateral cm, height cm, end cm, cosine) of hanging `chain[1:]` as
    right sibling lanes off `chain[0]`'s polyline, the OpenDRIVE road's
    reference line (laneOffset +0.5 * w_0). Each lane is compared with the
    head both ways (its stations on the head, the head's stations on it)."""
    ref = _xyz(lane_by_idx[chain[0]])
    widths = [float(lane_by_idx[idx].get("width_cm", 350.0)) for idx in chain]
    pts0 = lane_by_idx[chain[0]]["points"]
    tan0 = [_unit_planar_tangent(pts0, k) for k in range(len(pts0))]
    lat = dz = end = 0.0
    cos_min = 1.0
    cum = 0.5 * widths[0]
    for m in range(1, len(chain)):
        ptsm = lane_by_idx[chain[m]]["points"]
        lane = _xyz(lane_by_idx[chain[m]])
        tanm = [_unit_planar_tangent(ptsm, k) for k in range(len(ptsm))]
        off = cum + 0.5 * widths[m]
        for a, ta, b, tb_, sign in (
            (lane, tanm, ref, tan0, 1.0),
            (ref, tan0, lane, tanm, -1.0),
        ):
            for x, y, z, k in _stations(a):
                pr = _project_xyz(b, x, y)
                if pr is None:
                    return math.inf, math.inf, math.inf, -1.0
                tb, zb, i, f = pr
                lat = max(lat, abs(sign * tb - off))
                dz = max(dz, abs(z - zb))
                if k is not None:  # ZoneGraph's vertex tangents, interpolated on b
                    vx = (1.0 - f) * tb_[i][0] + f * tb_[i + 1][0]
                    vy = (1.0 - f) * tb_[i][1] + f * tb_[i + 1][1]
                    n = math.hypot(vx, vy)
                    if n > 1e-9:
                        cos_min = min(cos_min, (ta[k][0] * vx + ta[k][1] * vy) / n)
        for k, (hx, hy) in ((0, tan0[0]), (-1, tan0[-1])):
            end = max(
                end, abs((lane[k][0] - ref[k][0]) * hx + (lane[k][1] - ref[k][1]) * hy)
            )
        cum += widths[m]
    return lat, dz, end, cos_min


def _parallel_chain_geometry_ok(lane_by_idx: dict[int, dict], chain: list[int]) -> bool:
    """Verify that hanging `chain[1:]` as right sibling lanes off `chain[0]`'s
    reference line places every lane within the PARALLEL_* tolerances of its
    authored ZoneGraph polyline (see _parallel_errors)."""
    if len(chain) <= 1:
        return True
    lat, dz, end, cos_min = _parallel_errors(lane_by_idx, chain)
    return (
        lat <= PARALLEL_LAT_TOL_CM
        and dz <= PARALLEL_Z_TOL_CM
        and end <= PARALLEL_END_TOL_CM
        and cos_min >= PARALLEL_COS_MIN
    )


def _build_parallel_chains(
    lanes: list[dict],
    emitted: set[int],
    lane_to_junction: dict[int, str],
    ltypes: dict[int, str],
    relaxed: bool = False,
    strict: set[int] | frozenset = frozenset(),
) -> list[list[int]]:
    """Build ordered Left -> Right chains of co-parallel same-direction lanes
    outside junctions, refined to fixed-point endpoint compatibility so every
    multi-lane `<road>` has unambiguous OpenDRIVE road/lane links.

    `relaxed` lets lanes whose continuations are different roads share a road
    (convert() then joins them through a synthetic junction, see
    _branch_junctions) and accepts exit/exit and entry/entry pairs. Lanes in
    `strict` keep the original rules."""
    lane_by_idx = {ln["index"]: ln for ln in lanes if ln["index"] in emitted}

    def can_pair(left_idx: int, right_idx: int) -> bool:
        if left_idx == right_idx:
            return False
        if left_idx in lane_to_junction or right_idx in lane_to_junction:
            return False
        lt_a, lt_b = ltypes.get(left_idx), ltypes.get(right_idx)
        if relaxed and left_idx not in strict and right_idx not in strict:
            if lt_a != lt_b or lt_a not in ("driving", "entry", "exit"):
                return False
        elif lt_a != "driving" or lt_b != "driving":
            return False
        a, b = lane_by_idx[left_idx], lane_by_idx[right_idx]
        ta, tb = a.get("tags", []), b.get("tags", [])
        if road_class(ta) != road_class(tb):
            return False
        return _parallel_chain_geometry_ok(lane_by_idx, [left_idx, right_idx])

    right_nbr: dict[int, int] = {}
    left_nbr: dict[int, int] = {}
    bad_flags = {"OppositeDirection", "Splitting", "Merging"}

    for idx in sorted(lane_by_idx):
        ln = lane_by_idx[idx]
        r_cands = [
            lk["dest"]
            for lk in ln.get("links", [])
            if lk.get("type") == "Adjacent"
            and "Right" in lk.get("flags", ())
            and not (bad_flags & set(lk.get("flags", ())))
            and lk.get("dest") in lane_by_idx
        ]
        if len(r_cands) != 1:
            continue
        r_idx = r_cands[0]
        # Require reciprocal Left link on r_idx with no splitting/merging/opposite flags.
        l_cands = [
            lk["dest"]
            for lk in lane_by_idx[r_idx].get("links", [])
            if lk.get("type") == "Adjacent"
            and "Left" in lk.get("flags", ())
            and not (bad_flags & set(lk.get("flags", ())))
            and lk.get("dest") in lane_by_idx
        ]
        if l_cands == [idx] and can_pair(idx, r_idx):
            right_nbr[idx] = r_idx
            left_nbr[r_idx] = idx

    chains: list[list[int]] = []
    visited: set[int] = set()
    for ln in lanes:
        idx = ln["index"]
        if idx not in lane_by_idx or idx in visited:
            continue
        if idx in left_nbr:
            continue  # Wait until we hit the leftmost head of this chain (unless cyclic).
        cur = [idx]
        visited.add(idx)
        nxt = right_nbr.get(idx)
        while nxt is not None and nxt not in visited:
            if _parallel_chain_geometry_ok(lane_by_idx, cur + [nxt]):
                cur.append(nxt)
                visited.add(nxt)
                nxt = right_nbr.get(nxt)
            else:
                break
        chains.append(cur)

    for ln in lanes:
        idx = ln["index"]
        if idx in lane_by_idx and idx not in visited:
            chains.append([idx])
            visited.add(idx)

    # Iteratively split any multi-lane chain whose lanes do not share the same
    # longitudinal road/junction predecessor and successor.
    while True:
        chain_of: dict[int, int] = {}
        pos_in_chain: dict[int, int] = {}
        for ci, ch in enumerate(chains):
            for pos, lidx in enumerate(ch):
                chain_of[lidx] = ci
                pos_in_chain[lidx] = pos

        def end_signature(ci: int, lidx: int, link_type: str, rel: bool = False):
            targets = []
            for lk in lane_by_idx[lidx].get("links", []):
                if lk.get("type") != link_type:
                    continue
                dest = lk.get("dest")
                if dest not in lane_by_idx:
                    continue
                dj = lane_to_junction.get(dest)
                if dj:
                    targets.append(("junction", dj, 0))
                else:
                    dci = chain_of[dest]
                    if dci == ci:
                        # Self-loop onto same chain cannot be represented on one road.
                        return ("SELF", lidx)
                    targets.append(("road", dci, pos_in_chain[dest]))
            if not targets:
                return ("NONE", None)
            juncs = {t[1] for t in targets if t[0] == "junction"}
            roads_t = [(t[1], t[2]) for t in targets if t[0] == "road"]
            if juncs and not roads_t and len(juncs) == 1:
                return ("JUNCTION", next(iter(juncs)))
            if len(roads_t) == 1 and not juncs:
                return ("ROAD", roads_t[0][0], roads_t[0][1])
            if rel and roads_t and not juncs:
                return ("ROADS", None)
            # Ambiguous / fork outside junction: isolate this lane so it never
            # corrupts a neighbour's multi-lane road link.
            return ("ISOLATE", lidx)

        new_chains: list[list[int]] = []
        changed = False
        for ci, ch in enumerate(chains):
            if len(ch) <= 1:
                new_chains.append(ch)
                continue

            # Partition contiguous runs of `ch` that share compatible (out, in) road/junction targets
            # AND target distinct lanes when linking road-to-road.
            runs: list[list[int]] = []
            cur_run: list[int] = []
            cur_key = None
            used_out_lanes: set[int] = set()
            used_in_lanes: set[int] = set()

            rel = relaxed and not any(x in strict for x in ch)
            for lidx in ch:
                osig = end_signature(ci, lidx, "Outgoing", rel)
                isig = end_signature(ci, lidx, "Incoming", rel)
                if osig[0] in ("SELF", "ISOLATE") or isig[0] in ("SELF", "ISOLATE"):
                    if cur_run:
                        runs.append(cur_run)
                        cur_run = []
                        cur_key = None
                    runs.append([lidx])
                    continue

                okey = (osig[0], osig[1])
                ikey = (isig[0], isig[1])
                out_lane = osig[2] if osig[0] == "ROAD" else None
                in_lane = isig[2] if isig[0] == "ROAD" else None
                if rel:
                    # Different continuations are joined by a synthetic junction.
                    if osig[0] in ("ROAD", "ROADS"):
                        okey, out_lane = ("RD", None), None
                    if isig[0] in ("ROAD", "ROADS"):
                        ikey, in_lane = ("RD", None), None

                conflict = cur_key is not None and (
                    (okey, ikey) != cur_key
                    or (out_lane is not None and out_lane in used_out_lanes)
                    or (in_lane is not None and in_lane in used_in_lanes)
                )
                if conflict:
                    runs.append(cur_run)
                    cur_run = []
                    used_out_lanes = set()
                    used_in_lanes = set()

                if not cur_run:
                    cur_key = (okey, ikey)
                    used_out_lanes = set()
                    used_in_lanes = set()
                cur_run.append(lidx)
                if out_lane is not None:
                    used_out_lanes.add(out_lane)
                if in_lane is not None:
                    used_in_lanes.add(in_lane)

            if cur_run:
                runs.append(cur_run)

            if len(runs) > 1:
                changed = True
                for r in runs:
                    # Re-verify geometry whenever chain head changes (r[0] != ch[0]).
                    if len(r) <= 1 or _parallel_chain_geometry_ok(lane_by_idx, r):
                        new_chains.append(r)
                    else:
                        for single in r:
                            new_chains.append([single])
            else:
                new_chains.append(ch)

        chains = new_chains
        if not changed:
            break

    # Preserve deterministic ordering by first lane's appearance in `lanes`.
    order_of = {ln["index"]: pos for pos, ln in enumerate(lanes)}
    chains.sort(key=lambda ch: order_of[ch[0]])
    return chains


# --------------------------------------------------------------------------
# Pockets: turn-pocket flares and diverging / converging ramp tapers
# --------------------------------------------------------------------------
# A flare is a lane whose lateral offset from its neighbour grows from ~0 to a
# full lane spacing (or shrinks back), so it cannot be a rigid sibling lane
# under the PARALLEL_* tolerances of _parallel_chain_geometry_ok. Left as its own
# `<road>` it overlaps its neighbour's mesh over the whole taper and no lane
# change onto it is possible. A `pocket` attaches it to the neighbour's road
# instead: roadnetwork_to_xodr.py writes it as an extra lane whose width follows
# a smoothstep over the taper (new laneSection per taper boundary).
POCKET_TOL_CM = 15.0  # lateral tolerance of the taper profile
POCKET_MIN_TAPER_CM = 500.0  # a shorter taper would need an absurd width gradient
POCKET_END_SNAP_CM = 300.0  # pocket and parent starting/ending within 3 m are aligned
_POCKET_LANE_TYPES = ("driving", "entry", "exit")


def _polyline_xy(lane: dict) -> tuple[list[tuple[float, float]], list[float]]:
    pts = [(p["pos"][0], p["pos"][1]) for p in lane["points"]]
    cum = [0.0]
    for a, b in itertools.pairwise(pts):
        cum.append(cum[-1] + math.hypot(b[0] - a[0], b[1] - a[1]))
    return pts, cum


def _project_signed(
    poly: list[tuple[float, float]], cum: list[float], px: float, py: float
) -> tuple[float, float]:
    """(s, t) of the point of `poly` closest to (px, py): chord-length position
    and lateral offset, positive to the RIGHT of travel (Unreal is left-handed,
    so the right normal of tangent (ux, uy) is (-uy, ux))."""
    best = None
    for i in range(len(poly) - 1):
        x0, y0 = poly[i]
        dx, dy = poly[i + 1][0] - x0, poly[i + 1][1] - y0
        ll = dx * dx + dy * dy
        if ll < 1e-9:
            continue
        f = max(0.0, min(1.0, ((px - x0) * dx + (py - y0) * dy) / ll))
        qx, qy = x0 + f * dx, y0 + f * dy
        d2 = (px - qx) ** 2 + (py - qy) ** 2
        if best is None or d2 < best[0]:
            n = math.sqrt(ll)
            best = (d2, cum[i] + f * n, ((px - qx) * (-dy) + (py - qy) * dx) / n)
    return (best[1], best[2]) if best else (0.0, 0.0)


def _classify_taper(
    tt: list[float], wn: float, tol: float
) -> tuple[str | None, int, str]:
    """Classify the lateral profile `tt` (cm, positive away from the parent) of a
    candidate lane's vertices. Returns (kind, k, reason):

    open  - starts inside the parent lane (tt[0] <= wn/2), tapers outward, and
            holds the neighbour position `wn` from vertex k to the end
    close - the mirror image: holds `wn` up to vertex k, then tapers to the parent
    """

    def opening(seq: list[float]) -> tuple[int, str]:
        n = len(seq)
        if seq[0] > 0.5 * wn:
            return -1, "starts_beyond_parent"
        k = n - 1
        while k > 0 and abs(seq[k - 1] - wn) <= tol:
            k -= 1
        if abs(seq[-1] - wn) > tol:
            return -1, (
                "diverges_beyond_neighbour"
                if max(seq) > wn + tol
                else "stops_short_of_neighbour"
            )
        if k < 1:
            return -1, "parallel"
        if any(seq[j + 1] < seq[j] - tol or seq[j] > wn + tol for j in range(k)):
            return -1, "non_monotone"
        return k, ""

    if abs(tt[0] - wn) <= tol and abs(tt[-1] - wn) <= tol:
        return None, -1, "parallel_not_grouped"
    k, why_open = opening(tt)
    if k >= 0:
        return "open", k, ""
    kr, why_close = opening(tt[::-1])
    if kr >= 0:
        return "close", len(tt) - 1 - kr, ""
    if why_open == "starts_beyond_parent":
        return None, -1, why_close
    return None, -1, why_open


def _attach_pockets(
    lanes: list[dict],
    lane_by_idx: dict[int, dict],
    lane_to_junction: dict[int, str],
    ltypes: dict[int, str],
    chains: list[list[int]],
    stats: dict,
    rejects: list | None = None,
    branchy: set[int] | frozenset = frozenset(),
) -> tuple[list[list[int]], dict[int, list[dict]]]:
    """Fold flare lanes into their neighbour's road as pockets.

    Returns (chains without the pocket lanes, pockets keyed by the head lane of
    the parent's chain). Each pocket dict carries: lane, parent, side
    ('left' | 'right' of the parent), kind ('open' | 'close'), u0/u1 (taper start
    and end in the parent's vertex-index space, fractional), width_cm, and
    at_start/at_end (lane exists in the first/last lane section).
    Candidates come from Adjacent links of any flavour (Splitting/Merging as the
    ZoneGraph flags a flare, plain Left/Right for a pocket authored as a
    neighbour). Rejections are counted per reason in `stats['pocket_rejected_*']`.
    """
    chain_of: dict[int, int] = {}
    for ci, ch in enumerate(chains):
        for lidx in ch:
            chain_of[lidx] = ci
    removed: set[int] = set()
    pockets: dict[int, list[dict]] = defaultdict(list)
    used_sides: set[tuple[int, str]] = set()

    def sig(lidx: int, link_type: str) -> frozenset:
        out = set()
        for lk in lane_by_idx[lidx].get("links", []):
            d = lk.get("dest")
            if lk.get("type") != link_type or d not in lane_by_idx:
                continue
            j = lane_to_junction.get(d)
            out.add(("J", j) if j else ("R", chain_of[d]))
        return frozenset(out)

    def try_pocket(par: int, pk: int):
        """(pocket | None, reason, rank). rank orders reasons by how far the
        candidate got, so the most informative one is reported."""
        lp, lk_ = lane_by_idx[par], lane_by_idx[pk]
        tp, tk = lp.get("tags", []), lk_.get("tags", [])
        if par in lane_to_junction or pk in lane_to_junction:
            return None, "junction_lane", 0
        if len(chains[chain_of[pk]]) != 1 or pk in removed:
            return None, "pocket_in_multilane_road", 1
        ppoly, pcum = _polyline_xy(lp)
        kpoly, _ = _polyline_xy(lk_)
        prof = [_project_signed(ppoly, pcum, x, y) for x, y in kpoly]
        far = max(prof, key=lambda st: abs(st[1]))[1]
        side = "right" if far > 0 else "left"
        pch = chains[chain_of[par]]
        if pch[0] in branchy:
            return None, "parent_branches", 2
        if par != (pch[-1] if side == "right" else pch[0]):
            return None, "parent_not_outermost", 2
        if (chain_of[par], side) in used_sides:
            return None, "side_taken", 2
        wn = (
            float(lp.get("width_cm", 350.0)) + float(lk_.get("width_cm", 350.0))
        ) / 2.0
        sgn = 1.0 if side == "right" else -1.0
        tt = [sgn * t for _, t in prof]
        kind, k, why = _classify_taper(tt, wn, POCKET_TOL_CM)
        if kind is None:
            return None, why, 3
        n_par = len(lp["points"])
        s_par = pcum[-1]
        s_first, s_last = prof[0][0], prof[-1][0]

        def to_u(s: float) -> float:
            s = max(0.0, min(s_par, s))
            i = 0
            while i < n_par - 2 and pcum[i + 1] < s:
                i += 1
            seg = pcum[i + 1] - pcum[i]
            return i + ((s - pcum[i]) / seg if seg > 1e-9 else 0.0)

        s_k = prof[k][0]
        if kind == "open":
            at_start, at_end = s_first <= POCKET_END_SNAP_CM, True
            if s_par - s_last > POCKET_END_SNAP_CM:
                return None, "pocket_ends_before_parent", 3
            u0 = 0.0 if at_start else to_u(s_first)
            to_end = s_par - s_k <= POCKET_END_SNAP_CM
            u1 = float(n_par - 1) if to_end else to_u(s_k)
            taper_cm = (s_par if to_end else s_k) - (0.0 if at_start else s_first)
        else:
            at_start, at_end = True, s_par - s_last <= POCKET_END_SNAP_CM
            if s_first > POCKET_END_SNAP_CM:
                return None, "pocket_starts_after_parent", 3
            from_start = s_k <= POCKET_END_SNAP_CM
            u0 = 0.0 if from_start else to_u(s_k)
            u1 = float(n_par - 1) if at_end else to_u(s_last)
            taper_cm = (s_par if at_end else s_last) - (0.0 if from_start else s_k)
        if taper_cm < POCKET_MIN_TAPER_CM:
            return None, "taper_too_short", 3

        # Topology: the merged road has ONE road-level successor and one
        # predecessor, so both lanes must continue into (or come from) the same
        # road or junction. A lane that leaves into a different road is a fork.
        p_in, k_in = sig(par, "Incoming"), sig(pk, "Incoming")
        p_out, k_out = sig(par, "Outgoing"), sig(pk, "Outgoing")
        if kind == "open":
            if at_end and (p_out != k_out or len(p_out) > 1):
                return None, "fork_into_different_roads", 4
            if at_start and not k_in <= p_in:
                return None, "pocket_has_other_predecessor", 4
            if not at_start and k_in:
                return None, "pocket_starts_mid_road_with_predecessor", 4
        else:
            if at_end and (p_out != k_out or len(p_out) > 1):
                return None, "merge_into_different_roads", 4
            if not at_end and k_out:
                return None, "pocket_ends_mid_road_with_successor", 4
        if (
            ltypes.get(par) not in _POCKET_LANE_TYPES
            or ltypes.get(par) != ltypes.get(pk)
            or road_class(tp) != road_class(tk)
        ):
            return None, "lane_class_mismatch", 4
        if pk in pockets:
            # pk carries a pocket of its own (a flare of a flare). Folding pk
            # into par would leave that pocket keyed by a road that no longer
            # exists, and its lane would vanish from the output.
            return None, "chained_pocket", 5
        return (
            {
                "lane": pk,
                "parent": par,
                "side": side,
                "kind": kind,
                "u0": u0,
                "u1": u1,
                "width_cm": float(lk_.get("width_cm", 350.0)),
                "n_points": n_par,
                "taper_cm": taper_cm,
                "at_start": at_start,
                "at_end": at_end,
            },
            "",
            5,
        )

    def reject(a: int, b: int, lk: dict, why: str) -> None:
        stats["pocket_rejected_" + why] += 1
        if rejects is not None:
            rejects.append(
                {
                    "lanes": [a, b],
                    "reason": why,
                    "flags": sorted(set(lk.get("flags", ()))),
                    "at": lane_by_idx[a]["points"][0]["pos"][:2],
                }
            )

    seen: set[tuple[int, int]] = set()
    for ln in lanes:
        a = ln["index"]
        if a not in lane_by_idx:
            continue
        for lk in ln.get("links", []):
            b = lk.get("dest")
            if (
                lk.get("type") != "Adjacent"
                or b not in lane_by_idx
                or a == b
                or "OppositeDirection" in lk.get("flags", ())
            ):
                continue
            pair = (min(a, b), max(a, b))
            if pair in seen:
                continue
            seen.add(pair)
            if (
                chain_of[a] == chain_of[b]
                or a in lane_to_junction
                or b in lane_to_junction
            ):
                continue
            stats["pocket_candidates"] += 1
            if a in removed or b in removed:
                # One lane is a pocket already; the other could only become a
                # pocket of that pocket, which a road cannot hold.
                reject(a, b, lk, "chained_pocket")
                continue
            tries = []
            for par, pk in ((a, b), (b, a)):
                res = try_pocket(par, pk)
                if res[0] is not None:
                    # prefer the longer parent chain, then a RIGHT pocket (the
                    # parent's reference line and laneOffset stay untouched)
                    pref = (len(chains[chain_of[par]]), res[0]["side"] == "right", -par)
                    tries.append((pref, res[0]))
            if not tries:
                reasons = [try_pocket(a, b), try_pocket(b, a)]
                reject(a, b, lk, max(reasons, key=lambda r: r[2])[1])
                continue
            _, pocket = max(tries, key=lambda t: t[0])
            par, pk = pocket["parent"], pocket["lane"]
            pockets[chains[chain_of[par]][0]].append(pocket)
            used_sides.add((chain_of[par], pocket["side"]))
            removed.add(pk)
            old = chain_of[pk]
            chain_of[pk] = chain_of[par]
            chains[old] = []
            stats["pockets_" + pocket["kind"]] += 1
            stats["pockets_" + pocket["side"]] += 1
    return [ch for ch in chains if ch], dict(pockets)


def _road_orders(ch: list[int], pockets: list[dict]) -> tuple[list[int], list[int]]:
    """Lane indices in OpenDRIVE id order (-1, -2, ...) for the first and the
    last laneSection of a road: left pockets, the chain, right pockets."""

    def order(first: bool) -> list[int]:
        here = [p for p in pockets if p["at_start" if first else "at_end"]]
        return (
            [p["lane"] for p in here if p["side"] == "left"]
            + list(ch)
            + [p["lane"] for p in here if p["side"] == "right"]
        )

    return order(True), order(False)


# --------------------------------------------------------------------------
# Branch junctions: forks, merges and diverging continuations outside junctions
# --------------------------------------------------------------------------
# An OpenDRIVE road has ONE successor and ONE predecessor road. A lane that
# continues into two roads (fork), two lanes that continue into one (merge) or
# lanes of one road that continue into different roads cannot be written as
# plain road links: CARLA follows only the successor link, so the second
# branch is unreachable. Such a road-end cluster becomes a synthetic junction.
# Every incoming road is cut half a segment before its end; the cut piece is
# copied once per lane edge into a one-lane connecting road that ends exactly
# where the next road starts (ZoneGraph links share the vertex, gap 0).
BRANCH_MIN_STUB_CM = 20.0  # a shorter stub is not a usable road
BRANCH_VERTEX_CUT_CM = 100.0  # last segment at least this long: cut at its vertex


def _mid_vertex(a: dict, b: dict) -> dict:
    """Cubic Hermite midpoint of segment a -> b with chord-scaled tangents, the
    same curve roadnetwork_to_xodr.build_road fits, as a ZoneGraph point."""
    p0, p1 = a["pos"], b["pos"]
    chord = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
    t0 = _unit_planar_tangent([a, b], 0)
    t1 = _unit_planar_tangent([a, b], 1)
    m0 = (t0[0] * chord, t0[1] * chord)
    m1 = (t1[0] * chord, t1[1] * chord)
    x = 0.5 * (p0[0] + p1[0]) + 0.125 * (m0[0] - m1[0])
    y = 0.5 * (p0[1] + p1[1]) + 0.125 * (m0[1] - m1[1])
    dx = 1.5 * (p1[0] - p0[0]) - 0.25 * (m0[0] + m1[0])
    dy = 1.5 * (p1[1] - p0[1]) - 0.25 * (m0[1] + m1[1])
    n = math.hypot(dx, dy) or 1.0
    return {"pos": [x, y, 0.5 * (p0[2] + p1[2])], "tangent": [dx / n, dy / n, 0.0]}


def _cut_last(pts: list[dict], vertex: bool) -> tuple[list[dict], list[dict]]:
    """(kept, stub): `kept` ends where `stub` starts; `stub` ends at pts[-1]."""
    if vertex:
        return pts[:-1], pts[-2:]
    mid = _mid_vertex(pts[-2], pts[-1])
    return pts[:-1] + [mid], [mid, pts[-1]]


def _last_chord(pts: list[dict]) -> float:
    a, b = pts[-2]["pos"], pts[-1]["pos"]
    return math.hypot(b[0] - a[0], b[1] - a[1])


def _branch_junctions(
    roads: list[dict],
    junctions: list[dict],
    chains: list[list[int]],
    pockets_of: dict[int, list[dict]],
    lane_by_idx: dict[int, dict],
    lane_to_junction: dict[int, str],
    lane_map_start: dict[int, tuple[str, int]],
    lane_map_end: dict[int, tuple[str, int]],
    prefix: str,
    stats: dict,
    zero_start: set[int] = frozenset(),
    zero_end: set[int] = frozenset(),
) -> set[int]:
    """Replace every road-end cluster that plain links cannot express by a
    synthetic junction. Returns the lanes of multi-lane chains that sit in a
    cluster which could not be converted (the caller regroups them strictly)."""
    rec = {r["id"]: r for r in roads}
    lanes_of = {f"{prefix}_l{ch[0]}": ch for ch in chains}
    pocket_roads = {f"{prefix}_l{h}" for h in pockets_of}

    fwd: set[tuple[int, int]] = set()
    bwd: set[tuple[int, int]] = set()
    real_out: set[str] = set()
    real_in: set[str] = set()
    for u, ln in lane_by_idx.items():
        if u in lane_to_junction:
            continue
        for lk in ln.get("links", []):
            v, t = lk.get("dest"), lk.get("type")
            if v not in lane_by_idx or t not in ("Outgoing", "Incoming"):
                continue
            if v in lane_to_junction:
                (real_out if t == "Outgoing" else real_in).add(
                    (lane_map_end if t == "Outgoing" else lane_map_start)[u][0]
                )
            elif t == "Outgoing":
                fwd.add((u, v))
            else:
                bwd.add((v, u))
    edges = fwd | bwd
    stats["branch_asymmetric_edges"] += len(fwd ^ bwd)
    # A pocket lane that opens (closes) at width 0 on a road end is not linked
    # when its parent lane already links the same neighbour road.
    n_out: dict[tuple[int, str], int] = defaultdict(int)
    n_in: dict[tuple[int, str], int] = defaultdict(int)
    for u, v in edges:
        n_out[(u, lane_map_start[v][0])] += 1
        n_in[(v, lane_map_end[u][0])] += 1
    kept_edges = {
        (u, v)
        for u, v in edges
        if not (v in zero_start and n_out[(u, lane_map_start[v][0])] > 1)
        and not (u in zero_end and n_in[(v, lane_map_end[u][0])] > 1)
    }
    stats["branch_zero_width_edges_dropped"] += len(edges) - len(kept_edges)
    edges = kept_edges

    uf: dict[tuple[str, str], tuple[str, str]] = {}

    def find(x):
        uf.setdefault(x, x)
        while uf[x] != x:
            uf[x] = uf[uf[x]]
            x = uf[x]
        return x

    for u, v in edges:
        uf[find(("e", lane_map_end[u][0]))] = find(("s", lane_map_start[v][0]))
    comps: dict = {}
    for u, v in sorted(edges):
        c = comps.setdefault(
            find(("e", lane_map_end[u][0])), {"e": set(), "s": set(), "edges": []}
        )
        c["e"].add(lane_map_end[u][0])
        c["s"].add(lane_map_start[v][0])
        c["edges"].append((u, v))

    retry: set[int] = set()
    counters: dict[str, int] = defaultdict(int)
    n_conn = 0
    for c in sorted(comps.values(), key=lambda c: c["edges"][0]):
        es, ss, ed = c["e"], c["s"], c["edges"]
        if len(es) == 1 and len(ss) == 1 and not (es & real_out) and not (ss & real_in):
            outs = [lane_map_end[u][1] for u, _ in ed]
            ins = [lane_map_start[v][1] for _, v in ed]
            if (es | ss) & pocket_roads:
                # Two lanes of a pocket road may share one lane of the next
                # road; plain links express that.
                stats["branch_plain_links"] += 1
                continue
            if len(set(outs)) == len(outs) and len(set(ins)) == len(ins):
                stats["branch_plain_links"] += 1
                continue
        why = ""
        if es & pocket_roads:
            why = "pocket_road_end"
        elif (es & real_out) or (ss & real_in):
            why = "real_junction_mixed"
        elif es & ss:
            why = "self_loop"
        else:
            for r in es:
                if _last_chord(rec[r]["points"]) < BRANCH_MIN_STUB_CM or any(
                    _last_chord(lane_by_idx[u]["points"]) < BRANCH_MIN_STUB_CM
                    for u in lanes_of[r]
                ):
                    why = "stub_too_short"
        if why:
            stats["branch_skipped_" + why] += 1
            stats["branch_skipped_edges_" + why] += len(ed)
            for r in es | ss:
                if len(lanes_of.get(r, ())) > 1:
                    retry.update(lanes_of[r])
            continue

        kind = "fk" if len(es) == 1 else ("mg" if len(ss) == 1 else "br")
        jid = f"{prefix}_{kind}{counters[kind]}"
        counters[kind] += 1
        stats[
            "branch_junctions_" + {"fk": "fork", "mg": "merge", "br": "mixed"}[kind]
        ] += 1
        conns: list[dict] = []
        centre = None
        for r in sorted(es):
            rr, ch = rec[r], lanes_of[r]
            head_pts = rr["points"]
            vertex = (
                len(head_pts) >= 3 and _last_chord(head_pts) >= BRANCH_VERTEX_CUT_CM
            )
            kept, _ = _cut_last(head_pts, vertex)
            rr["points"] = kept
            rr["successor"] = {"type": "junction", "id": jid}
            rr["lane_succ_ids"] = [None] * len(ch)
            if centre is None:
                centre = list(head_pts[-1]["pos"])
            by_lane: dict[int, list[int]] = defaultdict(list)
            for u, v in ed:
                if u in ch:
                    by_lane[u].append(v)
            for pos, u in enumerate(ch):
                if len({lane_map_start[v][0] for v in by_lane.get(u, ())}) > 1:
                    stats["forks_outside_junctions"] -= 1
                w_u = float(lane_by_idx[u].get("width_cm", 350.0))
                for v in sorted(by_lane.get(u, ())):
                    _, stub = _cut_last(
                        [
                            {"pos": p["pos"], "tangent": p.get("tangent", [0, 0, 0])}
                            for p in lane_by_idx[u]["points"]
                        ],
                        vertex,
                    )
                    cid = f"{prefix}_b{n_conn}"
                    n_conn += 1
                    s_rid, s_lane = lane_map_start[v]
                    roads.append(
                        {
                            "id": cid,
                            "points": stub,
                            "lane_width_cm": w_u,
                            "lane_widths_cm": [w_u],
                            "unidirectional": True,
                            "lane_count": 1,
                            "lane_offset_cm": w_u / 2.0,
                            "lane_succ_ids": [s_lane],
                            "lane_pred_ids": [-(pos + 1)],
                            "is_freeway": rr["is_freeway"],
                            "road_type": rr["road_type"],
                            "speed_kmh": rr["speed_kmh"],
                            "lane_type": rr["lane_type"],
                            "tags": rr["tags"],
                            "junction": jid,
                            "successor": {
                                "type": "road",
                                "id": s_rid,
                                "contact": "start",
                            },
                            "predecessor": {"type": "road", "id": r, "contact": "end"},
                        }
                    )
                    conns.append(
                        {
                            "incoming": r,
                            "connecting": cid,
                            "contact": "start",
                            "lane_links": [[-(pos + 1), -1]],
                        }
                    )
        for r in sorted(ss):
            rec[r]["predecessor"] = {"type": "junction", "id": jid}
            rec[r]["lane_pred_ids"] = [None] * len(rec[r]["lane_pred_ids"])
        junctions.append(
            {"id": jid, "center": centre or [0, 0, 0], "connections": conns}
        )
        stats["branch_connectors"] += len(conns)
    return retry


def _branchy_chains(
    chains: list[list[int]],
    lane_by_idx: dict[int, dict],
    lane_to_junction: dict[int, str],
) -> set[int]:
    """Heads of multi-lane chains whose lanes continue into different roads."""
    chain_of = {lidx: ci for ci, ch in enumerate(chains) for lidx in ch}

    def sig(lidx: int, t: str) -> frozenset:
        out = set()
        for lk in lane_by_idx[lidx].get("links", []):
            d = lk.get("dest")
            if lk.get("type") == t and d in lane_by_idx:
                j = lane_to_junction.get(d)
                out.add(("J", j) if j else ("R", chain_of[d]))
        return frozenset(out)

    out = set()
    for ch in chains:
        if len(ch) < 2:
            continue
        for t in ("Outgoing", "Incoming"):
            sigs = [sig(x, t) for x in ch]
            if any(len(x) > 1 for x in sigs) or len(set(sigs)) > 1:
                out.add(ch[0])
    return out


# --------------------------------------------------------------------------
# Merging cuts: a lane that joins its neighbour from far away
# --------------------------------------------------------------------------
# A merging lane B starts more than one lane spacing away from lane A and
# converges onto it. A pocket must start at full width, so both lanes are cut
# where the lateral offset equals the spacing: A -> A1, A2 and B -> B1, B2.
# B2 then closes onto A2 as an ordinary pocket, and B1 reaches A2's road
# through a synthetic merge junction (see _branch_junctions).


def _hermite_vertex(a: dict, b: dict, f: float) -> dict:
    """Point at fraction f of segment a -> b on the cubic Hermite curve with
    chord-scaled tangents that roadnetwork_to_xodr.build_road fits."""
    p0, p1 = a["pos"], b["pos"]
    chord = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
    t0 = _unit_planar_tangent([a, b], 0)
    t1 = _unit_planar_tangent([a, b], 1)
    m0 = (t0[0] * chord, t0[1] * chord)
    m1 = (t1[0] * chord, t1[1] * chord)
    f2, f3 = f * f, f * f * f
    h00, h10, h01, h11 = 2 * f3 - 3 * f2 + 1, f3 - 2 * f2 + f, -2 * f3 + 3 * f2, f3 - f2
    d00, d10, d01, d11 = (
        6 * f2 - 6 * f,
        3 * f2 - 4 * f + 1,
        -6 * f2 + 6 * f,
        3 * f2 - 2 * f,
    )
    x = h00 * p0[0] + h10 * m0[0] + h01 * p1[0] + h11 * m1[0]
    y = h00 * p0[1] + h10 * m0[1] + h01 * p1[1] + h11 * m1[1]
    dx = d00 * p0[0] + d10 * m0[0] + d01 * p1[0] + d11 * m1[0]
    dy = d00 * p0[1] + d10 * m0[1] + d01 * p1[1] + d11 * m1[1]
    n = math.hypot(dx, dy) or 1.0
    return {
        "pos": [x, y, p0[2] + f * (p1[2] - p0[2])],
        "tangent": [dx / n, dy / n, 0.0],
    }


def _split_lane_points(
    pts: list[dict], seg: int, f: float, snap_cm: float = 30.0
) -> tuple[list[dict], list[dict]] | None:
    """Split a polyline at fraction f of segment `seg`. A cut within `snap_cm`
    of an existing vertex reuses that vertex. None if either half would have
    fewer than two points."""
    a, b = pts[seg], pts[seg + 1]
    chord = math.hypot(b["pos"][0] - a["pos"][0], b["pos"][1] - a["pos"][1])
    if f * chord <= snap_cm:
        cut_i, cut = seg, None
    elif (1.0 - f) * chord <= snap_cm:
        cut_i, cut = seg + 1, None
    else:
        cut_i, cut = seg, _hermite_vertex(a, b, f)
    if cut is None:
        if cut_i < 1 or cut_i > len(pts) - 2:
            return None
        return pts[: cut_i + 1], pts[cut_i:]
    return pts[: seg + 1] + [cut], [cut] + pts[seg + 1 :]


def _cut_merging_lanes(
    lanes: list[dict], emitted: set[int], ltypes: dict[int, str], stats: dict
) -> list[dict]:
    """Return `lanes` with every qualifying merging pair cut in two (see above).
    New lanes get fresh indices and join `emitted` / `ltypes`. The first half
    keeps the original index, so links into the lane stay valid."""
    by = {ln["index"]: ln for ln in lanes}
    adj: dict[int, set[int]] = defaultdict(set)
    for ln in lanes:
        a = ln["index"]
        if a not in emitted:
            continue
        for lk in ln.get("links", []):
            b = lk.get("dest")
            if (
                lk.get("type") == "Adjacent"
                and b in emitted
                and b != a
                and "OppositeDirection" not in lk.get("flags", ())
            ):
                adj[a].add(b)
                adj[b].add(a)
    next_idx = max(by) + 1
    out_lanes: dict[int, dict] = {}
    extra: list[dict] = []

    def cur(i: int) -> dict:
        return out_lanes.get(i, by[i])

    def outs(i: int) -> list[int]:
        return [
            lk["dest"]
            for lk in by[i].get("links", [])
            if lk.get("type") == "Outgoing" and lk.get("dest") in emitted
        ]

    def plan(par: int, pk: int):
        lp, lk_ = by[par], by[pk]
        tp, tk = lp.get("tags", []), lk_.get("tags", [])
        if (
            "Intersection" in tp
            or "Intersection" in tk
            or adj[par] != {pk}
            or adj[pk] != {par}
        ):
            return None, "other_adjacent_or_junction"
        if (
            ltypes.get(par) not in _POCKET_LANE_TYPES
            or ltypes.get(par) != ltypes.get(pk)
            or road_class(tp) != road_class(tk)
        ):
            return None, "lane_class_mismatch"
        ppoly, pcum = _polyline_xy(lp)
        kpoly, kcum = _polyline_xy(lk_)
        prof = [_project_signed(ppoly, pcum, x, y) for x, y in kpoly]
        far = max(prof, key=lambda st: abs(st[1]))[1]
        sgn = 1.0 if far > 0 else -1.0
        tt = [sgn * t for _, t in prof]
        wn = (
            float(lp.get("width_cm", 350.0)) + float(lk_.get("width_cm", 350.0))
        ) / 2.0
        if tt[0] <= wn + POCKET_TOL_CM:
            return None, "not_far_at_start"
        if tt[-1] > 0.5 * wn:
            return None, "does_not_converge"
        if any(tt[j + 1] > tt[j] + POCKET_TOL_CM for j in range(len(tt) - 1)):
            return None, "non_monotone"
        j = next(j for j in range(len(tt) - 1) if tt[j + 1] <= wn)
        f = (tt[j] - wn) / (tt[j] - tt[j + 1])
        rem = (1.0 - f) * (kcum[j + 1] - kcum[j]) + kcum[-1] - kcum[j + 1]
        if rem < POCKET_MIN_TAPER_CM:
            return None, "taper_too_short"
        kcut = _split_lane_points(lk_["points"], j, f)
        if kcut is None:
            return None, "cut_at_lane_end"
        cx, cy = kcut[0][-1]["pos"][:2]
        s_cut, _ = _project_signed(ppoly, pcum, cx, cy)
        i = 0
        while i < len(ppoly) - 2 and pcum[i + 1] < s_cut:
            i += 1
        seg = pcum[i + 1] - pcum[i]
        pcut = _split_lane_points(
            lp["points"], i, (s_cut - pcum[i]) / seg if seg > 1e-9 else 0.0
        )
        if pcut is None:
            return None, "cut_at_lane_end"
        op, ok = outs(par), outs(pk)
        same = set(op) == set(ok) or (
            len(op) == 1
            and len(ok) == 1
            and any(
                lk.get("dest") == ok[0] and lk.get("type") == "Adjacent"
                for lk in by[op[0]].get("links", [])
            )
        )
        if not same or len(op) > 1:
            return None, "different_continuation"
        return (pcut, kcut), ""

    def split(idx: int, halves: tuple[list[dict], list[dict]]) -> int:
        """Cut lane idx; returns the index of its second half. Built from the
        lane's current record: an earlier cut may have re-pointed its links."""
        nonlocal next_idx
        ln = cur(idx)
        new = next_idx
        next_idx += 1
        first = dict(
            ln,
            points=halves[0],
            links=[lk for lk in ln.get("links", []) if lk.get("type") == "Incoming"]
            + [{"dest": new, "type": "Outgoing", "flags": []}],
        )
        second = dict(
            ln,
            index=new,
            points=halves[1],
            links=[{"dest": idx, "type": "Incoming", "flags": []}]
            + [lk for lk in ln.get("links", []) if lk.get("type") == "Outgoing"],
        )
        out_lanes[idx] = first
        extra.append(second)
        emitted.add(new)
        ltypes[new] = ltypes[idx]
        for other in lanes:  # lanes that came from idx now come from its second half
            o = other["index"]
            if any(
                lk.get("dest") == idx and lk.get("type") == "Incoming"
                for lk in cur(o).get("links", [])
            ):
                out_lanes[o] = dict(
                    cur(o),
                    links=[
                        dict(lk, dest=new)
                        if (lk.get("dest") == idx and lk.get("type") == "Incoming")
                        else lk
                        for lk in cur(o)["links"]
                    ],
                )
        return new

    # Pairs in lane-index order, so the cuts and the indices of the new halves
    # do not depend on the order the lanes are listed in.
    pairs: set[tuple[int, int]] = set()
    for ln in lanes:
        a = ln["index"]
        if a not in emitted:
            continue
        for lk in ln.get("links", []):
            b = lk.get("dest")
            flags = lk.get("flags", ())
            if (
                lk.get("type") == "Adjacent"
                and b in emitted
                and b != a
                and "Merging" in flags
                and "OppositeDirection" not in flags
            ):
                pairs.add((min(a, b), max(a, b)))
    for a, b in sorted(pairs):
        if "Intersection" in by[a].get("tags", []) or "Intersection" in by[b].get(
            "tags", []
        ):
            continue
        res = [plan(a, b), plan(b, a)]
        ok = [
            (r, (p, k)) for r, (p, k) in zip(res, ((a, b), (b, a))) if r[0] is not None
        ]
        if not ok:
            stats["merge_cut_skipped_" + res[0][1]] += 1
            continue
        pcut, kcut = ok[0][0][0]
        par, pk = ok[0][1]
        fl_pk = next(x for x in by[par]["links"] if x.get("dest") == pk)["flags"]
        fl_par = next(x for x in by[pk]["links"] if x.get("dest") == par)["flags"]
        par2, pk2 = split(par, pcut), split(pk, kcut)
        for lane_i, other_i, fl in ((par2, pk2, fl_pk), (pk2, par2, fl_par)):
            tgt = next(e for e in extra if e["index"] == lane_i)
            tgt["links"] = tgt["links"] + [
                {"dest": other_i, "type": "Adjacent", "flags": list(fl)}
            ]
        for i_ in (par, pk):  # the first halves lose their Adjacent link
            out_lanes[i_]["links"] = [
                x for x in out_lanes[i_]["links"] if x.get("type") != "Adjacent"
            ]
        stats["merge_cuts"] += 1
    return [out_lanes.get(ln["index"], ln) for ln in lanes] + extra


def _convert_graph(
    graph: dict,
    *,
    keep_sidewalks: bool,
    single_lane_roads: bool,
    pockets: bool,
    branches: bool,
    pocket_rejects: list | None,
    strict: set[int],
    fix_ramp_crosswalks: bool = True,
    fix_median_turns: bool = True,
) -> dict | None:
    """Convert one ZoneGraph. `strict` holds lanes that must keep the pre-branch
    grouping rules; the result lists `retry_lanes` that the caller must add."""
    roads: list[dict] = []
    junctions: list[dict] = []
    crosswalks: list[dict] = []
    stats = defaultdict(int)
    retry_lanes: set[int] = set()
    # Index order, so the result does not depend on the order of the dump.
    lanes = sorted(graph.get("lanes", []), key=lambda ln: ln["index"])
    if not lanes:
        return None
    if fix_ramp_crosswalks:
        lanes = repair_ramp_crosswalks(lanes, stats)
    if fix_median_turns:
        lanes = repair_median_turns(lanes, stats)
    prefix = graph.get("actor", "zg")
    crosswalks.extend(extract_crosswalks(lanes))

    ltypes = resolve_lane_types(lanes)

    def drivable(ln: dict) -> bool:
        if keep_sidewalks:
            # Crossings are already emitted as crosswalk objects. As
            # sidewalk-typed roads as well they would lay sidewalk area
            # straight across the carriageway in the navmesh, over the
            # crosswalk area that tells a walker it is crossing.
            return "Crosswalk" not in ln.get("tags", [])
        return ltypes[ln["index"]] != "sidewalk"

    # A lane becomes a road iff it is drivable and has real geometry.
    emitted: set[int] = set()
    for ln in lanes:
        if not drivable(ln):
            stats["skipped_sidewalk_lanes"] += 1
            continue
        if len(ln.get("points", [])) < 2:
            stats["skipped_short"] += 1
            continue
        emitted.add(ln["index"])

    if branches and pockets and not single_lane_roads:
        lanes = _cut_merging_lanes(lanes, emitted, ltypes, stats)

    # Groups are still needed, but only to identify junctions: an
    # Adjacent-linked cluster of emitted lanes containing an Intersection
    # lane is one junction. Restricting to emitted lanes prevents skipped
    # Pedestrian Intersection lanes from creating empty junctions or pulling
    # adjacent lanes into them.
    emitted_lanes = [ln for ln in lanes if ln["index"] in emitted]
    lane_by_idx = {ln["index"]: ln for ln in emitted_lanes}
    lane_to_junction: dict[int, str] = {}
    for gi, group in enumerate(group_lanes(emitted_lanes)):
        members = [emitted_lanes[i] for i in group]
        if any("Intersection" in m.get("tags", []) for m in members):
            jid = f"{prefix}_j{gi}"
            for m in members:
                lane_to_junction[m["index"]] = jid

    if single_lane_roads:
        chains = [[ln["index"]] for ln in emitted_lanes]
    else:
        chains = _build_parallel_chains(
            lanes, emitted, lane_to_junction, ltypes, relaxed=branches, strict=strict
        )
    pockets_of: dict[int, list[dict]] = {}
    if pockets and not single_lane_roads:
        branchy = (
            _branchy_chains(chains, lane_by_idx, lane_to_junction)
            if branches
            else set()
        )
        chains, pockets_of = _attach_pockets(
            lanes,
            lane_by_idx,
            lane_to_junction,
            ltypes,
            chains,
            stats,
            pocket_rejects,
            branchy=branchy,
        )

    # Every emitted lane maps to (road_id, odr_lane_id): -1 for single-lane
    # roads, -1..-k (left to right) for grouped roads. A road with pockets
    # has several laneSections whose ids differ (a left pocket shifts every
    # lane by one), so the id a link must use depends on the road end it
    # touches: lane_map_start for links into the road's first section,
    # lane_map_end for links out of its last one.
    lane_map_start: dict[int, tuple[str, int]] = {}
    lane_map_end: dict[int, tuple[str, int]] = {}
    orders: dict[int, tuple[list[int], list[int]]] = {}
    for ch in chains:
        rid = f"{prefix}_l{ch[0]}"
        first, last = _road_orders(ch, pockets_of.get(ch[0], []))
        orders[ch[0]] = (first, last)
        for pos, lidx in enumerate(first):
            lane_map_start[lidx] = (rid, -(pos + 1))
        for pos, lidx in enumerate(last):
            lane_map_end[lidx] = (rid, -(pos + 1))
    # A pocket that opens or closes at a road end has width 0 there; links
    # prefer the full-width lane when a lane offers both.
    zero_start = {
        p["lane"]
        for pl in pockets_of.values()
        for p in pl
        if p["kind"] == "open" and p["u0"] <= 0.0
    }
    zero_end = {
        p["lane"]
        for pl in pockets_of.values()
        for p in pl
        if p["kind"] == "close" and p["u1"] >= p["n_points"] - 1
    }

    def prefer_full_width(lk: dict) -> int:
        d, t = lk.get("dest"), lk.get("type")
        return int(
            (t == "Outgoing" and d in zero_start) or (t == "Incoming" and d in zero_end)
        )

    pocket_rids = {f"{prefix}_l{h}" for h in pockets_of}
    used_junctions: set[str] = set()
    for ch in chains:
        head_idx = ch[0]
        head_ln = lane_by_idx[head_idx]
        rid = f"{prefix}_l{head_idx}"
        tags = head_ln.get("tags", [])
        jid = lane_to_junction.get(head_idx)
        n_lanes = len(ch)
        pk_list = pockets_of.get(head_idx, [])
        first, last = orders[head_idx]
        pos_first = {lidx: i for i, lidx in enumerate(first)}
        pos_last = {lidx: i for i, lidx in enumerate(last)}
        if n_lanes > 1:
            stats["multilane_roads"] += 1
            stats["grouped_parallel_lanes"] += n_lanes
        if pk_list:
            stats["pocket_roads"] += 1
            if n_lanes == 1:
                stats["multilane_roads_from_pockets"] += 1

        succ = pred = None
        lane_succ_ids: list[int | None] = [None] * len(last)
        lane_pred_ids: list[int | None] = [None] * len(first)

        for lidx in list(ch) + [p["lane"] for p in pk_list]:
            ln = lane_by_idx[lidx]
            succ_targets = set()
            for lk in sorted(ln.get("links", []), key=prefer_full_width):
                t = lk.get("type")
                if t not in ("Outgoing", "Incoming"):
                    continue
                dest = lk.get("dest")
                dest_map = lane_map_start if t == "Outgoing" else lane_map_end
                if dest not in dest_map:
                    stats["unresolved_links"] += 1
                    continue
                dest_rid, dest_lane_id = dest_map[dest]
                dj = lane_to_junction.get(dest)
                if dj and dj != jid:
                    cand = {"type": "junction", "id": dj}
                    cand_lane = None
                else:
                    cand = {
                        "type": "road",
                        "id": dest_rid,
                        "contact": "start" if t == "Outgoing" else "end",
                    }
                    cand_lane = dest_lane_id

                if t == "Outgoing":
                    succ_targets.add((cand["type"], cand["id"]))
                    if succ is None:
                        succ = cand
                    pos = pos_last.get(lidx)
                    if (
                        pos is not None
                        and lane_succ_ids[pos] is None
                        and cand["type"] == "road"
                        and cand["id"] == succ["id"]
                    ):
                        lane_succ_ids[pos] = cand_lane
                elif t == "Incoming":
                    if pred is None:
                        pred = cand
                    pos = pos_first.get(lidx)
                    if (
                        pos is not None
                        and lane_pred_ids[pos] is None
                        and cand["type"] == "road"
                        and cand["id"] == pred["id"]
                    ):
                        lane_pred_ids[pos] = cand_lane

            if len(succ_targets) > 1:
                stats["forks_outside_junctions"] += 1

        if succ is None and pred is None:
            stats["roads_without_links"] += 1
        if succ is None:
            stats["roads_without_successor"] += 1

        widths = [float(lane_by_idx[lidx].get("width_cm", 350.0)) for lidx in ch]
        width0 = widths[0]
        road_rec = {
            "id": rid,
            "points": [
                {"pos": p["pos"], "tangent": p.get("tangent", [0, 0, 0])}
                for p in head_ln["points"]
            ],
            "lane_width_cm": width0,
            "lane_widths_cm": widths,
            # Directed right-hand lane(s) -1..-k. laneOffset = +w_0/2 places
            # lane -1's centre on the leftmost ZoneGraph lane's centreline, and
            # lanes -2..-k tile immediately to its right.
            "unidirectional": True,
            "lane_count": n_lanes,
            "lane_offset_cm": width0 / 2.0,
            "lane_succ_ids": lane_succ_ids,
            "lane_pred_ids": lane_pred_ids,
            "is_freeway": "Freeway" in tags,
            "road_type": road_type_name(tags),
            "speed_kmh": road_speed_kmh(tags),
            "lane_type": ltypes[head_idx],
            "tags": tags,
            **(
                {
                    "pockets": [
                        {k: v for k, v in p.items() if k != "parent"} for p in pk_list
                    ]
                }
                if pk_list
                else {}
            ),
            **({"junction": jid} if jid else {}),
            **({"successor": succ} if succ else {}),
            **({"predecessor": pred} if pred else {}),
        }
        roads.append(road_rec)
        stats["connecting_roads" if jid else "roads"] += 1
        if jid:
            used_junctions.add(jid)

    # Junction records, with connections resolved from each incoming road's
    # specific lane id (-1..-k) into the connecting road's lane -1. Incoming
    # links are read in the order the road records used (full-width lanes
    # first), so a connection names the lane its connecting road starts on.
    junction_lanes: dict[str, list[dict]] = defaultdict(list)
    for ln in lanes:
        jid = lane_to_junction.get(ln["index"])
        if jid is not None and ln["index"] in emitted:
            junction_lanes[jid].append(ln)
    rec_of = {r["id"]: r for r in roads}
    for jid in sorted(used_junctions):
        conns = []
        seen_pairs: set[tuple[str, str]] = set()
        centre = None
        for ln in junction_lanes[jid]:
            idx = ln["index"]
            conn_rid = lane_map_start[idx][0]
            if centre is None and ln.get("points"):
                centre = ln["points"][0]["pos"]
            for lk in sorted(ln.get("links", []), key=prefer_full_width):
                if lk.get("type") != "Incoming":
                    continue
                src = lk.get("dest")
                if src in lane_map_end and lane_to_junction.get(src) != jid:
                    inc_rid, inc_lane_id = lane_map_end[src]
                    if (inc_rid, conn_rid) not in seen_pairs:
                        seen_pairs.add((inc_rid, conn_rid))
                        conns.append(
                            {
                                "incoming": inc_rid,
                                "connecting": conn_rid,
                                "contact": "start",
                                "lane_links": [[inc_lane_id, -1]],
                            }
                        )
                    elif inc_rid in pocket_rids:
                        # A second lane of a pocket road feeds the same
                        # connecting road: a lane that merges inside the
                        # junction. CARLA reads only the connecting lane's
                        # predecessor (MapBuilder::GetJunctionLanes), so this
                        # lane gets a copy of the connecting road of its own.
                        cid = f"{conn_rid}_p{-inc_lane_id}"
                        if cid in rec_of:
                            continue
                        base = rec_of[conn_rid]
                        copy = dict(
                            base,
                            id=cid,
                            points=list(base["points"]),
                            lane_pred_ids=[inc_lane_id],
                            lane_succ_ids=list(base["lane_succ_ids"]),
                            predecessor={
                                "type": "road",
                                "id": inc_rid,
                                "contact": "end",
                            },
                        )
                        roads.append(copy)
                        rec_of[cid] = copy
                        conns.append(
                            {
                                "incoming": inc_rid,
                                "connecting": cid,
                                "contact": "start",
                                "lane_links": [[inc_lane_id, -1]],
                            }
                        )
                        stats["junction_merge_connectors"] += 1
        junctions.append(
            {"id": jid, "center": centre or [0, 0, 0], "connections": conns}
        )
        if not conns:
            stats["junctions_without_connections"] += 1
    if branches and not single_lane_roads:
        retry_lanes |= _branch_junctions(
            roads,
            junctions,
            chains,
            pockets_of,
            lane_by_idx,
            lane_to_junction,
            lane_map_start,
            lane_map_end,
            prefix,
            stats,
            zero_start,
            zero_end,
        )
    return {
        "roads": roads,
        "junctions": junctions,
        "crosswalks": crosswalks,
        "stats": stats,
        "retry_lanes": retry_lanes,
    }


def convert(
    doc: dict,
    *,
    keep_sidewalks: bool = False,
    single_lane_roads: bool = False,
    pockets: bool = True,
    pocket_rejects: list | None = None,
    branches: bool | None = None,
    branch_attempts: int = 5,
    fix_ramp_crosswalks: bool = True,
    fix_median_turns: bool = True,
) -> dict:
    """Convert ZoneGraph lanes into OpenDRIVE-ready roads, junctions, and crosswalks.

    Co-parallel same-direction non-intersection vehicle lanes (`Adjacent` Left/Right
    with no `OppositeDirection`, `Splitting`, or `Merging`, within the PARALLEL_*
    tolerances, and compatible endpoints) are grouped into
    multi-lane unidirectional `<road>` records (`lane_count = k`, `lane_widths_cm`,
    `lane_offset_cm = 0.5 * w_0`) so CARLA's `Waypoint.get_left_lane()` /
    `get_right_lane()` and Traffic Manager lane changes work natively without
    introducing overlapping opposite-direction or gore-area road meshes.
    Pass `single_lane_roads=True` (`--single-lane-roads`) for 1-lane-per-road mode.
    `branches` (default: same as `pockets`) models every fork, merge and
    diverging-continuation outside a real junction as a synthetic junction.
    Lanes in a branch cluster that cannot be converted are regrouped strictly
    and the graph converted again, at most `branch_attempts` times; a graph
    that still needs a retry is converted without branch junctions and counted
    in `branch_retry_fallback`.
    """
    if branches is None:
        branches = pockets and not single_lane_roads
    roads: list[dict] = []
    junctions: list[dict] = []
    crosswalks: list[dict] = []
    stats = defaultdict(int)

    for graph in doc.get("zone_graphs", []):
        strict: set[int] = set()
        res = None
        fallback = False
        for attempt in range(branch_attempts + 1):
            use = branches and attempt < branch_attempts
            fallback = branches and not use
            rej: list | None = [] if pocket_rejects is not None else None
            res = _convert_graph(
                graph,
                keep_sidewalks=keep_sidewalks,
                single_lane_roads=single_lane_roads,
                pockets=pockets,
                branches=use,
                pocket_rejects=rej,
                strict=strict,
                fix_ramp_crosswalks=fix_ramp_crosswalks,
                fix_median_turns=fix_median_turns,
            )
            if res is None:
                break
            retry = res["retry_lanes"] - strict
            if not use or not retry:
                break
            strict |= retry
        if res is None:
            continue
        if fallback:
            stats["branch_retry_fallback"] += 1
        if pocket_rejects is not None:
            pocket_rejects.extend(rej or [])
        roads.extend(res["roads"])
        junctions.extend(res["junctions"])
        crosswalks.extend(res["crosswalks"])
        for k, v in res["stats"].items():
            stats[k] += v

    stats["crosswalks"] = len(crosswalks)

    return {
        "source": doc.get("source", "CitySample/ZoneGraph"),
        "map": doc.get("map", ""),
        "roads": roads,
        "junctions": junctions,
        "crosswalks": crosswalks,
        "_stats": dict(stats),
    }


def _pocket_selftests() -> list[str]:
    """Four synthetic networks (left pocket, right pocket, diverging ramp taper,
    pocket into a junction) plus the cases that must stay separate roads."""
    fails: list[str] = []

    def ss(u: float) -> float:
        u = max(0.0, min(1.0, u))
        return 3 * u * u - 2 * u**3

    def lane(idx, xs, ys, links, tags=("Vehicle",), width=350.0):
        return {
            "index": idx,
            "width_cm": width,
            "tags": list(tags),
            "points": [
                {"pos": [x, y, 0.0], "tangent": [1, 0, 0]} for x, y in zip(xs, ys)
            ],
            "links": [{"dest": d, "type": t, "flags": list(f)} for d, t, f in links],
        }

    def net(*lanes):
        return {
            "source": "selftest-pockets",
            "zone_graphs": [{"actor": "zg", "lanes": list(lanes)}],
        }

    def roads_of(out):
        return {r["id"]: r for r in out["roads"]}

    # Left pocket: lane 2 opens mid-block to the LEFT of lane 1 (Unreal -Y is
    # left), reaches the neighbour position 350 cm away and runs parallel to the
    # end of the road. It has no predecessor; lane 1 comes from feeder lane 0.
    xs = [1000, 1500, 2000, 2500, 4000, 6000]
    left = convert(
        net(
            lane(0, [-3000, 0], [0, 0], [(1, "Outgoing", ())]),
            lane(
                1,
                [0, 3000, 6000],
                [0, 0, 0],
                [(0, "Incoming", ()), (2, "Adjacent", ("Left",))],
            ),
            lane(
                2,
                xs,
                [-350 * ss((x - 1000) / 1500) for x in xs],
                [(1, "Adjacent", ("Right",))],
            ),
        )
    )
    rs = roads_of(left)
    if sorted(rs) != ["zg_l0", "zg_l1"]:
        fails.append(f"left pocket: expected roads zg_l0, zg_l1, got {sorted(rs)}")
    else:
        pk = rs["zg_l1"].get("pockets", [])
        if len(pk) != 1 or (
            pk[0]["side"],
            pk[0]["kind"],
            pk[0]["at_start"],
            pk[0]["at_end"],
        ) != ("left", "open", False, True):
            fails.append(f"left pocket: wrong pocket record {pk}")
        elif not 0.0 < pk[0]["u0"] < pk[0]["u1"] < 2.0:
            fails.append(f"left pocket: taper u0/u1 outside the road: {pk[0]}")
        if (
            rs["zg_l1"]["lane_pred_ids"] != [-1]
            or len(rs["zg_l1"]["lane_succ_ids"]) != 2
        ):
            fails.append(
                "left pocket: lane links must be indexed per section "
                f"(1 lane at the start, 2 at the end): {rs['zg_l1']['lane_pred_ids']}"
                f" / {rs['zg_l1']['lane_succ_ids']}"
            )
        if rs["zg_l0"]["lane_succ_ids"] != [-1]:
            fails.append(
                f"left pocket: feeder should link to lane -1, got {rs['zg_l0']['lane_succ_ids']}"
            )
    if left["_stats"].get("pockets_left") != 1:
        fails.append("left pocket: pockets_left stat missing")

    # Right pocket that CLOSES (lane drop): lane 2 runs 350 cm to the right of
    # lane 1, then converges onto it over the last 30 m. Both continue into
    # lane 3. It has its own feeder (lane 4), whose link must target the pocket.
    xs = [0, 1000, 3000, 4500, 6000]
    right = convert(
        net(
            lane(0, [-3000, 0], [0, 0], [(1, "Outgoing", ())]),
            lane(4, [-3000, 0], [350, 350], [(2, "Outgoing", ())]),
            lane(
                1,
                xs,
                [0] * 5,
                [(0, "Incoming", ()), (3, "Outgoing", ()), (2, "Adjacent", ("Right",))],
            ),
            lane(
                2,
                xs,
                [350, 350, 350, 350 * (1 - ss(0.5)), 0],
                [(4, "Incoming", ()), (3, "Outgoing", ()), (1, "Adjacent", ("Left",))],
            ),
            lane(3, [6000, 9000], [0, 0], [(1, "Incoming", ()), (2, "Incoming", ())]),
        )
    )
    rs = roads_of(right)
    if sorted(r for r in rs if not r.startswith("zg_b")) != [
        "zg_l0",
        "zg_l1",
        "zg_l3",
        "zg_l4",
    ]:
        fails.append(f"right pocket: expected roads zg_l0/l1/l3/l4, got {sorted(rs)}")
    else:
        pk = rs["zg_l1"].get("pockets", [])
        if len(pk) != 1 or (
            pk[0]["side"],
            pk[0]["kind"],
            pk[0]["at_start"],
            pk[0]["at_end"],
        ) != ("right", "close", True, True):
            fails.append(f"right pocket: wrong pocket record {pk}")
        conn_succ = {
            c["incoming"]: rs[c["connecting"]]["lane_succ_ids"]
            for j in right["junctions"]
            for c in j["connections"]
        }
        if conn_succ.get("zg_l4") != [-2] or conn_succ.get("zg_l0") != [-1]:
            fails.append(
                "right pocket: the feeders must join lanes -1 / -2 of the merged "
                f"road through a merge junction, got {conn_succ}"
            )
        if rs["zg_l3"]["predecessor"].get("id") != "zg_l1" or rs["zg_l3"][
            "lane_pred_ids"
        ] != [-1]:
            fails.append(
                f"right pocket: lane 3 should follow lane -1, got {rs['zg_l3']['lane_pred_ids']}"
            )
        if rs["zg_l1"]["lane_succ_ids"] != [-1, -1]:
            fails.append(
                "right pocket: both lanes must continue into lane -1 of the next road, "
                f"got {rs['zg_l1']['lane_succ_ids']}"
            )

    # Diverging ramp taper: two lanes leave one feeder together and spread to a
    # lane spacing over their whole length (Splitting flag, no Left/Right).
    xs = [0, 1000, 2000, 3000, 4000, 6000, 8000]
    taper_y = [350 * ss(x / 8000) for x in xs]
    taper = convert(
        net(
            lane(0, [-3000, 0], [0, 0], [(1, "Outgoing", ()), (2, "Outgoing", ())]),
            lane(
                1, xs, [0] * 7, [(0, "Incoming", ()), (2, "Adjacent", ("Splitting",))]
            ),
            lane(
                2, xs, taper_y, [(0, "Incoming", ()), (1, "Adjacent", ("Splitting",))]
            ),
        )
    )
    rs = roads_of(taper)
    if sorted(rs) != ["zg_l0", "zg_l1"]:
        fails.append(f"ramp taper: expected roads zg_l0, zg_l1, got {sorted(rs)}")
    else:
        pk = rs["zg_l1"].get("pockets", [])
        if len(pk) != 1 or (pk[0]["kind"], pk[0]["u0"], pk[0]["u1"]) != (
            "open",
            0.0,
            6.0,
        ):
            fails.append(
                f"ramp taper: expected one open pocket over the whole road, got {pk}"
            )
        if rs["zg_l0"]["lane_succ_ids"] != [-1]:
            fails.append(
                "ramp taper: the feeder must link to the full-width lane -1, not the "
                f"pocket that starts at width 0; got {rs['zg_l0']['lane_succ_ids']}"
            )
    if taper["_stats"].get("forks_outside_junctions"):
        fails.append(
            "ramp taper: the fork disappeared into one road, forks_outside_junctions "
            "should be 0"
        )

    # Pocket touching a junction: both lanes end in an Intersection lane of the
    # same junction, so the merged road has one successor (the junction) and a
    # connection per lane, from lane -1 and lane -2.
    xs = [0, 1000, 2000, 5000]
    jn = convert(
        net(
            lane(0, xs, [0] * 4, [(2, "Outgoing", ()), (1, "Adjacent", ("Right",))]),
            lane(
                1,
                xs,
                [350 * ss(x / 2000) for x in xs],
                [(3, "Outgoing", ()), (0, "Adjacent", ("Left",))],
            ),
            lane(
                2,
                [5000, 6000],
                [0, 0],
                [(0, "Incoming", ()), (4, "Outgoing", ()), (3, "Adjacent", ("Right",))],
                tags=("Vehicle", "Intersection"),
            ),
            lane(
                3,
                [5000, 6000],
                [350, 350],
                [(1, "Incoming", ()), (5, "Outgoing", ()), (2, "Adjacent", ("Left",))],
                tags=("Vehicle", "Intersection"),
            ),
            lane(4, [6000, 9000], [0, 0], [(2, "Incoming", ())]),
            lane(5, [6000, 9000], [350, 350], [(3, "Incoming", ())]),
        )
    )
    rs = roads_of(jn)
    if "zg_l1" in rs or len(rs.get("zg_l0", {}).get("pockets", [])) != 1:
        fails.append(
            f"junction pocket: expected lane 1 folded into zg_l0, roads {sorted(rs)}"
        )
    elif rs["zg_l0"].get("successor", {}).get("type") != "junction":
        fails.append(
            f"junction pocket: successor should be the junction, got {rs['zg_l0'].get('successor')}"
        )
    else:
        links = sorted(
            (c["connecting"], c["lane_links"][0][0])
            for j in jn["junctions"]
            for c in j["connections"]
            if c["incoming"] == "zg_l0"
        )
        if links != [("zg_l2", -1), ("zg_l3", -2)]:
            fails.append(
                f"junction pocket: connections should leave lane -1 and -2, got {links}"
            )
        if rs["zg_l3"]["lane_pred_ids"] != [-2] or rs["zg_l2"]["lane_pred_ids"] != [-1]:
            fails.append(
                "junction pocket: connecting roads must start on lanes -2 / -1"
            )

    # Stays separate: the two lanes leave for different roads (a fork needs a
    # junction), a lane that keeps diverging past the neighbour position, and
    # any lane when pockets are switched off.
    fork = net(
        lane(0, [-3000, 0], [0, 0], [(1, "Outgoing", ()), (2, "Outgoing", ())]),
        lane(
            1,
            xs,
            [0] * 4,
            [(0, "Incoming", ()), (3, "Outgoing", ()), (2, "Adjacent", ("Splitting",))],
        ),
        lane(
            2,
            xs,
            [350 * ss(x / 2000) for x in xs],
            [(0, "Incoming", ()), (4, "Outgoing", ()), (1, "Adjacent", ("Splitting",))],
        ),
        lane(3, [5000, 9000], [0, 0], [(1, "Incoming", ())]),
        lane(4, [5000, 9000], [350, 350], [(2, "Incoming", ())]),
    )
    out = convert(fork, branches=False)
    if (
        len(out["roads"]) != 5
        or out["_stats"].get("pocket_rejected_fork_into_different_roads") != 1
    ):
        fails.append(
            f"fork into two different roads must stay two roads (stats {out['_stats']})"
        )
    if convert(fork)["_stats"].get("branch_junctions_fork") != 1:
        fails.append("fork into two different roads must become a fork junction")
    xs2 = [0, 1000, 2000, 4000, 6000]
    away = convert(
        net(
            lane(0, xs2, [0] * 5, [(1, "Adjacent", ("Splitting",))]),
            lane(1, xs2, [0, 200, 500, 1000, 1500], [(0, "Adjacent", ("Splitting",))]),
        )
    )
    if (
        len(away["roads"]) != 2
        or away["_stats"].get("pocket_rejected_diverges_beyond_neighbour") != 1
    ):
        fails.append(
            f"a lane diverging past the neighbour position must stay a road ({away['_stats']})"
        )
    if (
        len(
            convert(
                net(
                    lane(0, xs, [0] * 4, [(1, "Adjacent", ("Splitting",))]),
                    lane(
                        1,
                        xs,
                        [350 * ss(x / 2000) for x in xs],
                        [(0, "Adjacent", ("Splitting",))],
                    ),
                ),
                pockets=False,
            )["roads"]
        )
        != 2
    ):
        fails.append("pockets=False must keep two roads")
    return fails


def _branch_selftests() -> list[str]:
    """Forks, merges, grouped lanes with diverging continuations, exit/exit
    grouping and the merging cut, each as a synthetic network."""
    fails: list[str] = []

    def lane(idx, xs, ys, links, tags=("Vehicle",), width=350.0):
        return {
            "index": idx,
            "width_cm": width,
            "tags": list(tags),
            "points": [
                {"pos": [x, y, 0.0], "tangent": [1, 0, 0]} for x, y in zip(xs, ys)
            ],
            "links": [{"dest": d, "type": t, "flags": list(f)} for d, t, f in links],
        }

    def net(*lanes):
        return {
            "source": "selftest-branches",
            "zone_graphs": [{"actor": "zg", "lanes": list(lanes)}],
        }

    def jconns(out, jid):
        j = next((j for j in out["junctions"] if j["id"] == jid), None)
        return j["connections"] if j else None

    # Fork: lane 0 continues into two different roads. Both branches must be
    # reachable, so the end of lane 0 becomes junction zg_fk0 with one
    # connecting road per branch and no road keeps a dangling link.
    fork = net(
        lane(0, [-3000, 0], [0, 0], [(1, "Outgoing", ()), (2, "Outgoing", ())]),
        lane(1, [0, 3000], [0, 0], [(0, "Incoming", ())]),
        lane(2, [0, 3000], [0, 1000], [(0, "Incoming", ())]),
    )
    out = convert(fork)
    rs = {r["id"]: r for r in out["roads"]}
    cons = jconns(out, "zg_fk0")
    if (
        cons is None
        or len(cons) != 2
        or out["_stats"].get("branch_junctions_fork") != 1
    ):
        fails.append(f"fork: expected junction zg_fk0 with 2 connections, got {cons}")
    else:
        if rs["zg_l0"]["successor"] != {"type": "junction", "id": "zg_fk0"}:
            fails.append(
                f"fork: incoming road must end in the junction, got {rs['zg_l0']['successor']}"
            )
        for rid in ("zg_l1", "zg_l2"):
            if rs[rid]["predecessor"] != {"type": "junction", "id": "zg_fk0"}:
                fails.append(
                    f"fork: {rid} must start at the junction, got {rs[rid]['predecessor']}"
                )
        targets = sorted(rs[c["connecting"]]["successor"]["id"] for c in cons)
        if targets != ["zg_l1", "zg_l2"] or any(
            rs[c["connecting"]]["junction"] != "zg_fk0" for c in cons
        ):
            fails.append(
                f"fork: connecting roads must reach both branches, got {targets}"
            )
        if abs(rs["zg_l0"]["points"][-1]["pos"][0] + 1500.0) > 1.0:
            fails.append(
                "fork: the incoming road must be cut half a segment before its end, "
                f"ends at {rs['zg_l0']['points'][-1]['pos']}"
            )
    if out["_stats"].get("forks_outside_junctions"):
        fails.append(f"fork: forks_outside_junctions should be 0, {out['_stats']}")
    if len(convert(fork, branches=False)["roads"]) != 3:
        fails.append("fork: branches=False must keep the three plain roads")

    # Merge: two incoming roads, one outgoing road -> junction zg_mg0.
    merge = net(
        lane(0, [-3000, 0], [0, 0], [(2, "Outgoing", ())]),
        lane(1, [-3000, 0], [1000, 0], [(2, "Outgoing", ())]),
        lane(2, [0, 3000], [0, 0], [(0, "Incoming", ()), (1, "Incoming", ())]),
    )
    out = convert(merge)
    cons = jconns(out, "zg_mg0")
    rs = {r["id"]: r for r in out["roads"]}
    if cons is None or sorted(c["incoming"] for c in cons) != ["zg_l0", "zg_l1"]:
        fails.append(
            f"merge: expected junction zg_mg0 fed by zg_l0 and zg_l1, got {cons}"
        )
    elif rs["zg_l2"]["predecessor"] != {"type": "junction", "id": "zg_mg0"}:
        fails.append(
            f"merge: outgoing road must start at the junction, got {rs['zg_l2']['predecessor']}"
        )

    # Parallel lanes that continue into different roads share one road; the
    # divergence becomes a fork junction with a connection per lane.
    par = net(
        lane(0, [0, 3000], [0, 0], [(1, "Adjacent", ("Right",)), (2, "Outgoing", ())]),
        lane(
            1, [0, 3000], [350, 350], [(0, "Adjacent", ("Left",)), (3, "Outgoing", ())]
        ),
        lane(2, [3000, 6000], [0, -1500], [(0, "Incoming", ())]),
        lane(3, [3000, 6000], [350, 1850], [(1, "Incoming", ())]),
    )
    out = convert(par)
    rs = {r["id"]: r for r in out["roads"]}
    cons = jconns(out, "zg_fk0") or []
    lane_links = sorted(
        (rs[c["connecting"]]["successor"]["id"], tuple(c["lane_links"][0]))
        for c in cons
    )
    if rs.get("zg_l0", {}).get("lane_count") != 2 or lane_links != [
        ("zg_l2", (-1, -1)),
        ("zg_l3", (-2, -1)),
    ]:
        fails.append(
            "diverging continuations: lanes must share a 2-lane road with one "
            f"connection per lane, got {rs.get('zg_l0', {}).get('lane_count')} {lane_links}"
        )
    if len(convert(par, branches=False)["roads"]) != 4:
        fails.append("diverging continuations: branches=False must keep four roads")

    # exit/exit pairs group like driving pairs.
    ramp = ("Vehicle", "Freeway", "Freeway Offramp")
    grp = net(
        lane(
            0,
            [0, 3000],
            [0, 0],
            [(1, "Adjacent", ("Right",)), (2, "Outgoing", ())],
            tags=ramp,
        ),
        lane(
            1,
            [0, 3000],
            [350, 350],
            [(0, "Adjacent", ("Left",)), (2, "Outgoing", ())],
            tags=ramp,
        ),
        lane(2, [3000, 6000], [0, 0], [(0, "Incoming", ()), (1, "Incoming", ())]),
    )
    out = convert(grp)
    if {r["id"]: r["lane_count"] for r in out["roads"]}.get("zg_l0") != 2:
        fails.append(
            f"exit/exit pair was not grouped: {[(r['id'], r['lane_count']) for r in out['roads']]}"
        )
    if len(convert(grp, branches=False)["roads"]) != 3:
        fails.append("exit/exit pair must stay separate without branches")

    # Merging cut: lane 1 arrives 14 m beside lane 0, converges to it over the
    # last 50 m. Both lanes are cut where the offset equals one lane spacing;
    # the tail becomes a closing pocket and the head joins through zg_mg0.
    xs = [0, 1000, 2000, 3000, 4000, 5000, 6000, 7000, 8000]
    ys_b = [1400, 1050, 700, 350, 250, 150, 80, 20, 0]
    cut = net(
        lane(10, [-3000, 0], [0, 0], [(0, "Outgoing", ())]),
        lane(11, [-3000, 0], [1400, 1400], [(1, "Outgoing", ())]),
        lane(
            0,
            xs,
            [0] * 9,
            [
                (10, "Incoming", ()),
                (12, "Outgoing", ()),
                (1, "Adjacent", ("Right", "Merging")),
            ],
        ),
        lane(
            1,
            xs,
            ys_b,
            [
                (11, "Incoming", ()),
                (12, "Outgoing", ()),
                (0, "Adjacent", ("Left", "Merging")),
            ],
        ),
        lane(12, [8000, 11000], [0, 0], [(0, "Incoming", ()), (1, "Incoming", ())]),
    )
    out = convert(cut)
    rs = {r["id"]: r for r in out["roads"]}
    pk = rs.get("zg_l13", {}).get("pockets", [])
    if (
        out["_stats"].get("merge_cuts") != 1
        or len(pk) != 1
        or (pk[0]["kind"], pk[0]["side"], pk[0]["at_start"]) != ("close", "right", True)
    ):
        fails.append(
            f"merging cut: expected zg_l13 with one closing right pocket, got {pk} "
            f"{ {k: v for k, v in out['_stats'].items() if 'cut' in k or 'pocket' in k} }"
        )
    else:
        cons = jconns(out, "zg_mg0") or []
        succ = sorted(tuple(rs[c["connecting"]]["lane_succ_ids"]) for c in cons)
        if sorted(c["incoming"] for c in cons) != ["zg_l0", "zg_l1"] or succ != [
            (-2,),
            (-1,),
        ]:
            fails.append(
                f"merging cut: both heads must join zg_l13 on lanes -1/-2, got {cons} {succ}"
            )
    if "merge_cuts" in convert(cut, branches=False)["_stats"]:
        fails.append("merging cut must not run with branches=False")
    return fails


def _fix_selftests() -> list[str]:
    """Regression cases: a flare of a flare, two merging cuts in a row, a
    pocket lane that merges inside a junction, the branch retry fallback, road
    classes, the station-based parallel check and turn bays."""
    fails: list[str] = []

    def ss(u: float) -> float:
        u = max(0.0, min(1.0, u))
        return 3 * u * u - 2 * u**3

    def lane(idx, xs, ys, links, tags=("Vehicle",), width=350.0):
        return {
            "index": idx,
            "width_cm": width,
            "tags": list(tags),
            "points": [
                {"pos": [x, y, 0.0], "tangent": [1, 0, 0]} for x, y in zip(xs, ys)
            ],
            "links": [{"dest": d, "type": t, "flags": list(f)} for d, t, f in links],
        }

    def net(lanes):
        return {
            "source": "selftest-fixes",
            "zone_graphs": [{"actor": "zg", "lanes": lanes}],
        }

    def high(ln, dz=25.0):
        for p in ln["points"]:
            p["pos"][2] = dz
        return ln

    def case(name, fn):
        try:
            fn()
        except (
            AssertionError,
            KeyError,
            IndexError,
            StopIteration,
            TypeError,
            ValueError,
        ) as e:  # report, do not abort the other cases
            fails.append(f"{name}: {type(e).__name__}: {e}")

    def nested_flare():
        # B opens off A, A opens off X (X has a feeder F). Whichever pair is
        # seen first, no lane may disappear, and the pocket of a pocket is
        # rejected with reason chained_pocket.
        xs = [0, 1000, 2000, 3000, 4000, 5000, 6000, 7000, 8000, 9000]
        ya = [350 * ss(x / 3000) for x in xs]
        yb = [a + 350 * ss((x - 4000) / 3000) for a, x in zip(ya, xs)]
        for ix, ia, ib in ((0, 1, 2), (2, 1, 0)):
            lanes = sorted(
                [
                    lane(
                        ix,
                        xs,
                        [0] * len(xs),
                        [(3, "Incoming", ()), (ia, "Adjacent", ("Right",))],
                    ),
                    lane(
                        ia,
                        xs,
                        ya,
                        [(ix, "Adjacent", ("Left",)), (ib, "Adjacent", ("Right",))],
                    ),
                    lane(ib, xs, yb, [(ia, "Adjacent", ("Left",))]),
                    lane(3, [-3000, 0], [0, 0], [(ix, "Outgoing", ())]),
                ],
                key=lambda ln: ln["index"],
            )
            rejects: list = []
            out = convert(net(lanes), pocket_rejects=rejects)
            kept = sorted(
                [int(r["id"][4:]) for r in out["roads"]]
                + [p["lane"] for r in out["roads"] for p in r.get("pockets", [])]
            )
            if kept != [0, 1, 2, 3]:
                fails.append(
                    f"flare of a flare (X={ix}, A={ia}, B={ib}): lanes {kept} survive, "
                    "expected 0-3"
                )
            if [r["reason"] for r in rejects] != ["chained_pocket"]:
                fails.append(
                    f"flare of a flare (X={ix}, A={ia}, B={ib}): expected one "
                    f"chained_pocket reject, got {[r['reason'] for r in rejects]}"
                )

    def chained_cuts():
        # Two merging cuts in a row: lanes 0/1 merge into lane 2, lanes 2/3 into
        # lane 4. Lane 2 is cut after the first cut re-pointed its predecessors,
        # so its first half must keep the redirected links; the result must not
        # depend on the order the lanes are listed in.
        xs = [0, 1000, 2000, 3000, 4000, 5000, 6000, 7000, 8000]
        ys = [1400, 1050, 700, 350, 250, 150, 80, 20, 0]
        xs2 = [x + 8000 for x in xs]
        lanes = [
            lane(10, [-3000, 0], [0, 0], [(0, "Outgoing", ())]),
            lane(11, [-3000, 0], [1400, 1400], [(1, "Outgoing", ())]),
            lane(13, [5000, 8000], [1400, 1400], [(3, "Outgoing", ())]),
            lane(
                0,
                xs,
                [0] * 9,
                [
                    (10, "Incoming", ()),
                    (2, "Outgoing", ()),
                    (1, "Adjacent", ("Right", "Merging")),
                ],
            ),
            lane(
                1,
                xs,
                ys,
                [
                    (11, "Incoming", ()),
                    (2, "Outgoing", ()),
                    (0, "Adjacent", ("Left", "Merging")),
                ],
            ),
            lane(
                2,
                xs2,
                [0] * 9,
                [
                    (0, "Incoming", ()),
                    (1, "Incoming", ()),
                    (4, "Outgoing", ()),
                    (3, "Adjacent", ("Right", "Merging")),
                ],
            ),
            lane(
                3,
                xs2,
                ys,
                [
                    (13, "Incoming", ()),
                    (4, "Outgoing", ()),
                    (2, "Adjacent", ("Left", "Merging")),
                ],
            ),
            lane(4, [16000, 19000], [0, 0], [(2, "Incoming", ()), (3, "Incoming", ())]),
        ]
        emitted = {ln["index"] for ln in lanes}
        stats: dict = defaultdict(int)
        cut = _cut_merging_lanes(lanes, set(emitted), resolve_lane_types(lanes), stats)
        by = {ln["index"]: ln for ln in cut}
        back = {"Outgoing": "Incoming", "Incoming": "Outgoing"}
        asym = [
            (i, lk["type"], lk["dest"])
            for i, ln in by.items()
            for lk in ln["links"]
            if lk["type"] in back
            and not any(
                x["dest"] == i and x["type"] == back[lk["type"]]
                for x in by[lk["dest"]]["links"]
            )
        ]
        if stats.get("merge_cuts") != 2 or asym:
            fails.append(
                f"chained merging cuts: {stats.get('merge_cuts')} cuts, links without "
                f"their reverse link: {asym}"
            )
        fwd = json.dumps(convert(net(lanes)), sort_keys=True)
        rev = json.dumps(convert(net(lanes[::-1])), sort_keys=True)
        if fwd != rev:
            fails.append("chained merging cuts: the result depends on the lane order")

    def junction_merge():
        # A closing pocket whose lane and its parent both enter junction lane 2.
        # CARLA follows a junction only through the connecting lane's
        # predecessor, so the pocket lane needs a connecting road of its own.
        xs = [0, 1000, 2000, 3000, 4000, 5000, 6000]
        out = convert(
            net(
                [
                    lane(
                        0,
                        xs,
                        [0] * 7,
                        [(2, "Outgoing", ()), (1, "Adjacent", ("Right",))],
                    ),
                    lane(
                        1,
                        xs,
                        [350 * (1 - ss((x - 2000) / 4000)) for x in xs],
                        [(2, "Outgoing", ()), (0, "Adjacent", ("Left",))],
                    ),
                    lane(
                        2,
                        [6000, 7000],
                        [0, 0],
                        [(0, "Incoming", ()), (1, "Incoming", ()), (3, "Outgoing", ())],
                        tags=("Vehicle", "Intersection"),
                    ),
                    lane(3, [7000, 10000], [0, 0], [(2, "Incoming", ())]),
                ]
            )
        )
        rs = {r["id"]: r for r in out["roads"]}
        conns = [c for j in out["junctions"] for c in j["connections"]]
        entry = sorted(
            (rs[c["connecting"]]["lane_pred_ids"][0], c["lane_links"])
            for c in conns
            if c["incoming"] == "zg_l0"
        )
        if len(rs.get("zg_l0", {}).get("pockets", [])) != 1 or entry != [
            (-2, [[-2, -1]]),
            (-1, [[-1, -1]]),
        ]:
            fails.append(
                f"junction merge: lanes -1 and -2 of zg_l0 need one connecting road "
                f"each, got {entry}"
            )
        elif any(
            rs[c["connecting"]]["successor"] != rs["zg_l2"]["successor"] for c in conns
        ):
            fails.append(
                "junction merge: the pocket lane's connecting road must lead where zg_l2 does"
            )

    def retry_fallback():
        # Two lanes that continue into different roads share a road, but the
        # fork cannot be cut (10 cm last segment): one strict retry is needed.
        # With a single attempt allowed, the graph falls back to plain links,
        # and the stats must say so.
        xs = [0, 2990, 3000]
        doc = net(
            [
                lane(
                    0, xs, [0, 0, 0], [(1, "Adjacent", ("Right",)), (2, "Outgoing", ())]
                ),
                lane(
                    1,
                    xs,
                    [350, 350, 350],
                    [(0, "Adjacent", ("Left",)), (3, "Outgoing", ())],
                ),
                lane(2, [3000, 6000], [0, -1500], [(0, "Incoming", ())]),
                lane(3, [3000, 6000], [350, 1850], [(1, "Incoming", ())]),
            ]
        )
        got = (
            convert(doc, branch_attempts=1)["_stats"].get("branch_retry_fallback"),
            convert(doc)["_stats"].get("branch_retry_fallback", 0),
        )
        if got != (1, 0):
            fails.append(
                f"branch retry fallback: expected 1 with one attempt and 0 by default, got {got}"
            )

    def road_classes():
        # Ramps are 50 km/h like City Density 3 lanes, but the two never share a road.
        ramp = ("Vehicle", "Freeway", "Freeway Onramp")
        city3 = ("Vehicle", "City", "Vehicle Density 3")
        for tags_b, n_roads in ((ramp, 1), (city3, 2)):
            out = convert(
                net(
                    [
                        lane(
                            0,
                            [0, 3000],
                            [0, 0],
                            [(1, "Adjacent", ("Right",))],
                            tags=ramp,
                        ),
                        lane(
                            1,
                            [0, 3000],
                            [350, 350],
                            [(0, "Adjacent", ("Left",))],
                            tags=tags_b,
                        ),
                    ]
                )
            )
            if len(out["roads"]) != n_roads:
                fails.append(
                    f"road classes: ramp beside {tags_b[-1]} gave {len(out['roads'])} "
                    f"roads, expected {n_roads}"
                )
        if road_speed_kmh(list(ramp)) != 50.0:
            fails.append(
                f"road classes: ramp speed {road_speed_kmh(list(ramp))}, expected 50"
            )
        # Trunk Road only marks the lanes long vehicles may use.
        trunk = ("Vehicle", "Freeway", "Trunk Road")
        out = convert(
            net(
                [
                    lane(
                        0,
                        [0, 3000],
                        [0, 0],
                        [(1, "Adjacent", ("Right",))],
                        tags=("Vehicle", "Freeway"),
                    ),
                    lane(
                        1,
                        [0, 3000],
                        [350, 350],
                        [(0, "Adjacent", ("Left",))],
                        tags=trunk,
                    ),
                ]
            )
        )
        if len(out["roads"]) != 1 or road_speed_kmh(list(trunk)) != 80.0:
            fails.append(
                f"road classes: freeway beside trunk lane gave {len(out['roads'])} roads "
                f"at {road_speed_kmh(list(trunk))} km/h, expected 1 road at 80"
            )

    def parallel_stations():
        # A neighbour sampled with other vertices and 0.25 m higher (crossfall)
        # shares the road; 0.4 m off sideways or 0.45 m higher it does not.
        xs = [0, 1000, 2000, 3000, 4000, 5000, 6000]
        xr = [0, 1500, 3000, 4500, 6000]
        for dy, dz, n in ((0.0, 25.0, 1), (40.0, 0.0, 2), (0.0, 45.0, 2)):
            out = convert(
                net(
                    [
                        lane(0, xs, [0] * len(xs), [(1, "Adjacent", ("Right",))]),
                        high(
                            lane(
                                1,
                                xr,
                                [350 + dy] * len(xr),
                                [(0, "Adjacent", ("Left",))],
                            ),
                            dz,
                        ),
                    ]
                )
            )
            if len(out["roads"]) != n:
                fails.append(
                    f"parallel stations: a lane {dy:.0f} cm off and {dz:.0f} cm higher "
                    f"gave {len(out['roads'])} roads, expected {n}"
                )

    def turn_bays():
        # Turn bays whose full-width part runs beside the through lane's
        # continuation, sampled with other vertices and 0.25 m higher. Opening:
        # the taper becomes a pocket of the through road, not a fork junction.
        # Closing: the full-width part becomes lane -2 of the through road, not
        # a road joined to the pocket through a merge junction.
        xs = [0, 1000, 2000, 3000, 4000]
        up = [350 * ss(x / 4000) for x in xs]
        opening = convert(
            net(
                [
                    lane(
                        0,
                        [-3000, 0],
                        [0, 0],
                        [(1, "Outgoing", ()), (2, "Outgoing", ())],
                    ),
                    lane(
                        1,
                        xs,
                        [0] * 5,
                        [
                            (0, "Incoming", ()),
                            (3, "Outgoing", ()),
                            (2, "Adjacent", ("Splitting",)),
                        ],
                    ),
                    lane(
                        2,
                        xs,
                        up,
                        [
                            (0, "Incoming", ()),
                            (4, "Outgoing", ()),
                            (1, "Adjacent", ("Splitting",)),
                        ],
                    ),
                    lane(
                        3,
                        [4000, 6000, 8000, 10000],
                        [0] * 4,
                        [(1, "Incoming", ()), (4, "Adjacent", ("Right",))],
                    ),
                    high(
                        lane(
                            4,
                            [4000, 7000, 10000],
                            [350] * 3,
                            [(2, "Incoming", ()), (3, "Adjacent", ("Left",))],
                        )
                    ),
                ]
            )
        )
        rs = {r["id"]: r for r in opening["roads"]}
        pk = [(p["lane"], p["kind"]) for p in rs.get("zg_l1", {}).get("pockets", [])]
        if (
            sorted(rs) != ["zg_l0", "zg_l1", "zg_l3"]
            or pk != [(2, "open")]
            or rs["zg_l1"]["lane_succ_ids"] != [-1, -2]
            or rs["zg_l3"]["lane_count"] != 2
            or opening["junctions"]
        ):
            fails.append(
                f"opening turn bay: roads {sorted(rs)}, pockets {pk}, "
                f"{len(opening['junctions'])} junctions; expected zg_l0, zg_l1 with "
                "lane 2 as an open pocket, zg_l3 with 2 lanes, no junction"
            )
        closing = convert(
            net(
                [
                    lane(
                        10,
                        [-6000, -4000, -2000, 0],
                        [0] * 4,
                        [(12, "Outgoing", ()), (11, "Adjacent", ("Right",))],
                    ),
                    high(
                        lane(
                            11,
                            [-6000, -3000, 0],
                            [350] * 3,
                            [(13, "Outgoing", ()), (10, "Adjacent", ("Left",))],
                        )
                    ),
                    lane(
                        12,
                        xs,
                        [0] * 5,
                        [
                            (10, "Incoming", ()),
                            (14, "Outgoing", ()),
                            (13, "Adjacent", ("Right",)),
                        ],
                    ),
                    lane(
                        13,
                        xs,
                        [350 - u for u in up],
                        [
                            (11, "Incoming", ()),
                            (14, "Outgoing", ()),
                            (12, "Adjacent", ("Left",)),
                        ],
                    ),
                    lane(
                        14,
                        [4000, 7000],
                        [0, 0],
                        [(12, "Incoming", ()), (13, "Incoming", ())],
                    ),
                ]
            )
        )
        rs = {r["id"]: r for r in closing["roads"]}
        pk = [(p["lane"], p["kind"]) for p in rs.get("zg_l12", {}).get("pockets", [])]
        if (
            sorted(rs) != ["zg_l10", "zg_l12", "zg_l14"]
            or pk != [(13, "close")]
            or rs["zg_l10"]["lane_succ_ids"] != [-1, -2]
            or closing["junctions"]
        ):
            fails.append(
                f"closing turn bay: roads {sorted(rs)}, pockets {pk}, "
                f"{len(closing['junctions'])} junctions; expected zg_l10 with 2 lanes, "
                "zg_l12 with lane 13 as a closing pocket, zg_l14, no junction"
            )

    for name, fn in (
        ("flare of a flare", nested_flare),
        ("chained merging cuts", chained_cuts),
        ("junction merge", junction_merge),
        ("branch retry fallback", retry_fallback),
        ("road classes", road_classes),
        ("parallel stations", parallel_stations),
        ("turn bays", turn_bays),
    ):
        case(name, fn)
    return fails


def _geometry_repair_selftests() -> list[str]:
    """Verify ramp-mouth crosswalk shifting (Issue #24) and divided-road
    left-turn median-nose reshaping (Issue #23)."""
    fails: list[str] = []

    def pt(x: float, y: float, tx: float, ty: float, z: float = 65.0) -> dict:
        return {"pos": [x, y, z], "tangent": [tx, ty, 0.0], "up": [0.0, 0.0, 1.0], "s": 0.0}

    # 1. Ramp-mouth crosswalk behind the concrete barrier (x = -150..-50 cm while ramp ends at x = 0).
    ramp_lanes = [
        {
            "index": 0,
            "zone_index": 10,
            "width_cm": 400.0,
            "tags": ["Vehicle", "Freeway", "Freeway Onramp"],
            "points": [pt(-4000.0, 0.0, 1.0, 0.0, 350.0), pt(0.0, 0.0, 1.0, 0.0, 65.0)],
            "links": [{"dest": 1, "type": "Outgoing", "flags": []}],
        },
        {
            "index": 1,
            "zone_index": 11,
            "width_cm": 400.0,
            "tags": ["Vehicle", "Intersection", "City"],
            "points": [pt(0.0, 0.0, 1.0, 0.0), pt(2500.0, 0.0, 1.0, 0.0)],
            "links": [{"dest": 0, "type": "Incoming", "flags": []}],
        },
        # Ramp-side crosswalk lane (y: -700 -> +700, angled behind x = 0 to x = -150)
        {
            "index": 2,
            "zone_index": 12,
            "width_cm": 100.0,
            "tags": ["Pedestrian", "City", "Crosswalk"],
            "points": [pt(50.0, -700.0, 0.0, 1.0), pt(-150.0, 700.0, 0.0, 1.0)],
            "links": [
                {"dest": 3, "type": "Adjacent", "flags": ["Left", "OppositeDirection"]},
                {"dest": 4, "type": "Outgoing", "flags": []},
            ],
        },
        # Intersection-side partner crosswalk lane
        {
            "index": 3,
            "zone_index": 12,
            "width_cm": 100.0,
            "tags": ["Pedestrian", "City", "Crosswalk"],
            "points": [pt(-50.0, 700.0, 0.0, -1.0), pt(150.0, -700.0, 0.0, -1.0)],
            "links": [
                {"dest": 2, "type": "Adjacent", "flags": ["Left", "OppositeDirection"]},
                {"dest": 5, "type": "Incoming", "flags": []},
            ],
        },
        # Corner lane leaving cw 2 -> sidewalk
        {
            "index": 4,
            "zone_index": 13,
            "width_cm": 100.0,
            "tags": ["Pedestrian", "Intersection", "City"],
            "points": [pt(-150.0, 700.0, 0.0, 1.0), pt(-160.0, 860.0, 0.0, 1.0)],
            "links": [{"dest": 2, "type": "Incoming", "flags": []}],
        },
        # Corner lane entering cw 3 from sidewalk
        {
            "index": 5,
            "zone_index": 13,
            "width_cm": 100.0,
            "tags": ["Pedestrian", "Intersection", "City"],
            "points": [pt(-60.0, 860.0, 0.0, -1.0), pt(-50.0, 700.0, 0.0, -1.0)],
            "links": [{"dest": 3, "type": "Outgoing", "flags": []}],
        },
    ]
    cw_stats: dict[str, int] = defaultdict(int)
    fixed_cw = repair_ramp_crosswalks(ramp_lanes, cw_stats)
    by_id = {ln["index"]: ln for ln in fixed_cw}
    if cw_stats["ramp_crosswalks_shifted"] != 2:
        fails.append(f"ramp crosswalks expected 2 shifted, got {cw_stats['ramp_crosswalks_shifted']}")
    cw2_min_x = min(p["pos"][0] for p in by_id[2]["points"])
    cw3_min_x = min(p["pos"][0] for p in by_id[3]["points"])
    if cw2_min_x < 149.9 or cw3_min_x < 249.9:
        fails.append(f"ramp crosswalks not cleared: cw2 min_x={cw2_min_x:.1f}, cw3 min_x={cw3_min_x:.1f}")
    seam_out = math.dist(by_id[2]["points"][-1]["pos"], by_id[4]["points"][0]["pos"])
    seam_in = math.dist(by_id[3]["points"][0]["pos"], by_id[5]["points"][-1]["pos"])
    if seam_out > 1e-3 or seam_in > 1e-3:
        fails.append(f"ramp corner seam broken: out={seam_out:.3f} cm, in={seam_in:.3f} cm")

    # 2. Divided road (median at y = 0, lanes at y = +300 heading +X and y = -300 heading -X)
    #    with a left turn leaving y = +300 -> heading -Y (x = +1200, y = -1500) across the median nose.
    med_lanes = [
        {
            "index": 10,
            "zone_index": 20,
            "width_cm": 400.0,
            "tags": ["Vehicle", "City"],
            "points": [pt(-3000.0, 300.0, 1.0, 0.0), pt(0.0, 300.0, 1.0, 0.0)],
            "links": [{"dest": 12, "type": "Outgoing", "flags": []}],
        },
        {
            "index": 11,
            "zone_index": 20,
            "width_cm": 400.0,
            "tags": ["Vehicle", "City"],
            "points": [pt(0.0, -300.0, -1.0, 0.0), pt(-3000.0, -300.0, -1.0, 0.0)],
            "links": [],
        },
        # Left turn curving toward median side (y = 0) immediately at x = 0
        {
            "index": 12,
            "zone_index": 21,
            "width_cm": 400.0,
            "tags": ["Vehicle", "Intersection", "City"],
            "points": [
                pt(0.0, 300.0, 1.0, 0.0),
                pt(500.0, 150.0, 0.8, -0.6),
                pt(1050.0, -450.0, 0.4, -0.9),
                pt(1300.0, -1500.0, 0.0, -1.0),
            ],
            "links": [
                {"dest": 10, "type": "Incoming", "flags": []},
                {"dest": 13, "type": "Outgoing", "flags": []},
            ],
        },
        {
            "index": 13,
            "zone_index": 22,
            "width_cm": 400.0,
            "tags": ["Vehicle", "City"],
            "points": [pt(1300.0, -1500.0, 0.0, -1.0), pt(1300.0, -4000.0, 0.0, -1.0)],
            "links": [{"dest": 12, "type": "Incoming", "flags": []}],
        },
        # Straight-through lane from lane 10 must stay untouched
        {
            "index": 14,
            "zone_index": 21,
            "width_cm": 400.0,
            "tags": ["Vehicle", "Intersection", "City"],
            "points": [pt(0.0, 300.0, 1.0, 0.0), pt(2600.0, 300.0, 1.0, 0.0)],
            "links": [
                {"dest": 10, "type": "Incoming", "flags": []},
                {"dest": 15, "type": "Outgoing", "flags": []},
            ],
        },
        {
            "index": 15,
            "zone_index": 23,
            "width_cm": 400.0,
            "tags": ["Vehicle", "City"],
            "points": [pt(2600.0, 300.0, 1.0, 0.0), pt(5000.0, 300.0, 1.0, 0.0)],
            "links": [{"dest": 14, "type": "Incoming", "flags": []}],
        },
    ]
    med_stats: dict[str, int] = defaultdict(int)
    fixed_med = repair_median_turns(med_lanes, med_stats)
    mby = {ln["index"]: ln for ln in fixed_med}
    if med_stats["median_turns_reshaped"] != 1:
        fails.append(f"median turns expected 1 reshaped, got {med_stats['median_turns_reshaped']}")
    turn_pts = mby[12]["points"]
    if math.dist(turn_pts[0]["pos"], [0.0, 300.0, 65.0]) > 1e-6 or math.dist(turn_pts[-1]["pos"], [1300.0, -1500.0, 65.0]) > 1e-6:
        fails.append("median turn endpoints drifted")
    # Second point sits at the end of the straight lead-in (x >= 500 cm, y == 300 cm -> 3.0 m from median center!)
    if turn_pts[1]["pos"][0] < 480.0 or abs(turn_pts[1]["pos"][1] - 300.0) > 5.0:
        fails.append(f"median turn did not hold straight lead-in past median nose: pt1={turn_pts[1]['pos']}")
    if mby[14]["points"] != med_lanes[4]["points"]:
        fails.append("straight-through lane was unexpectedly reshaped")

    return fails


def selftest() -> int:
    """Two vehicle lanes -> two roads; an Intersection lane -> a connecting road
    inside a junction; a pedestrian lane dropped. Links must resolve."""
    doc = {
        "source": "selftest",
        "zone_graphs": [
            {
                "actor": "zg",
                "lanes": [
                    # 0 and 1 are adjacent opposite-direction vehicle lanes. Under
                    # the one-road-per-lane model they stay SEPARATE roads - that is
                    # what stops their generated meshes overlapping.
                    {
                        "index": 0,
                        "width_cm": 400.0,
                        "tags": ["Vehicle"],
                        "points": [
                            {"pos": [0, 0, 0], "tangent": [1, 0, 0]},
                            {"pos": [1000, 0, 0], "tangent": [1, 0, 0]},
                        ],
                        "links": [
                            {
                                "dest": 1,
                                "type": "Adjacent",
                                "flags": ["Right", "OppositeDirection"],
                            },
                            {"dest": 2, "type": "Outgoing", "flags": []},
                        ],
                    },
                    {
                        "index": 1,
                        "width_cm": 400.0,
                        "tags": ["Vehicle"],
                        "points": [
                            {"pos": [0, 400, 0], "tangent": [1, 0, 0]},
                            {"pos": [1000, 400, 0], "tangent": [1, 0, 0]},
                        ],
                        "links": [{"dest": 0, "type": "Adjacent", "flags": ["Left"]}],
                    },
                    {
                        "index": 2,
                        "width_cm": 400.0,
                        "tags": ["Vehicle", "Intersection"],
                        "points": [
                            {"pos": [1000, 0, 0], "tangent": [1, 0, 0]},
                            {"pos": [1400, 200, 0], "tangent": [0, 1, 0]},
                        ],
                        "links": [{"dest": 0, "type": "Incoming", "flags": []}],
                    },
                    {
                        "index": 3,
                        "width_cm": 120.0,
                        "tags": ["Pedestrian"],
                        "points": [
                            {"pos": [0, -300, 0], "tangent": [1, 0, 0]},
                            {"pos": [1000, -300, 0], "tangent": [1, 0, 0]},
                        ],
                        "links": [],
                    },
                ],
            }
        ],
    }

    fails = []
    out = convert(doc)
    by_id = {r["id"]: r for r in out["roads"]}

    if sorted(by_id) != ["zg_l0", "zg_l1", "zg_l2"]:
        fails.append(f"expected roads zg_l0/l1/l2, got {sorted(by_id)}")
    if len(out["junctions"]) != 1:
        fails.append(f"expected 1 junction, got {len(out['junctions'])}")

    # geometry: each road carries exactly one lane, offset by half its width so
    # the lane centre sits on the ZoneGraph centreline
    for rid in ("zg_l0", "zg_l1", "zg_l2"):
        r = by_id.get(rid)
        if not r:
            continue
        if r["lane_count"] != 1 or not r["unidirectional"]:
            fails.append(f"{rid}: expected a single one-way lane")
        if abs(r["lane_offset_cm"] - r["lane_width_cm"] / 2) > 1e-9:
            fails.append(f"{rid}: lane_offset_cm should be half the width")

    # the pedestrian lane must not become a road
    if "zg_l3" in by_id:
        fails.append("pedestrian lane leaked into roads")
    if out["_stats"].get("skipped_sidewalk_lanes", 0) != 1:
        fails.append("pedestrian lane should have been counted as skipped")

    # junction membership
    jid = out["junctions"][0]["id"] if out["junctions"] else None
    if by_id.get("zg_l2", {}).get("junction") != jid:
        fails.append("zg_l2 should belong to the junction")
    if by_id.get("zg_l0", {}).get("junction"):
        fails.append("zg_l0 is an ordinary road and must not claim a junction")

    # THE FIX: longitudinal links must resolve, or vehicles run out of road
    r0 = by_id.get("zg_l0", {})
    if r0.get("successor", {}).get("type") != "junction":
        fails.append(
            f"zg_l0 successor should be the junction, got {r0.get('successor')}"
        )
    r2 = by_id.get("zg_l2", {})
    if r2.get("predecessor", {}).get("id") != "zg_l0":
        fails.append(f"zg_l2 predecessor should be zg_l0, got {r2.get('predecessor')}")

    # junction must reference its connecting road
    if out["junctions"]:
        conns = out["junctions"][0]["connections"]
        if not any(
            c["connecting"] == "zg_l2" and c["incoming"] == "zg_l0" for c in conns
        ):
            fails.append(f"junction connection zg_l0 -> zg_l2 missing: {conns}")

    kept = convert(doc, keep_sidewalks=True)
    if len(kept["roads"]) != 4:
        fails.append(f"--keep-sidewalks should yield 4 roads, got {len(kept['roads'])}")

    # Untagged sidewalk lanes (Big_City_LVL has 17 1 m lanes with tags=[] linked
    # only to Pedestrian/Crosswalk lanes) must inherit "sidewalk" from their
    # neighbours instead of defaulting to "driving" and creating dead-end
    # junction approaches.
    untagged_sw = {
        "source": "selftest-untagged-sidewalk",
        "zone_graphs": [
            {
                "actor": "zg",
                "lanes": [
                    {
                        "index": 0,
                        "width_cm": 100.0,
                        "tags": [],
                        "points": [{"pos": [0, 0, 0]}, {"pos": [500, 0, 0]}],
                        "links": [{"dest": 1, "type": "Outgoing", "flags": []}],
                    },
                    {
                        "index": 1,
                        "width_cm": 100.0,
                        "tags": ["Pedestrian", "Intersection"],
                        "points": [{"pos": [500, 0, 0]}, {"pos": [900, 0, 0]}],
                        "links": [{"dest": 0, "type": "Incoming", "flags": []}],
                    },
                ],
            }
        ],
    }
    sw_default = convert(untagged_sw)
    if sw_default["roads"] or sw_default["junctions"]:
        fails.append(
            f"untagged sidewalk leaked into driving network: {sw_default['roads']}"
        )
    sw_kept = convert(untagged_sw, keep_sidewalks=True)
    if {r["id"]: r["lane_type"] for r in sw_kept["roads"]} != {
        "zg_l0": "sidewalk",
        "zg_l1": "sidewalk",
    }:
        fails.append(
            f"untagged sidewalk did not inherit sidewalk type: {sw_kept['roads']}"
        )

    # Road-class speeds from ZoneGraph tags: freeway 80 (Trunk Road or not),
    # ramp 50, arterial 50, city 30.
    if (
        road_speed_kmh(["Freeway", "Trunk Road", "Vehicle"]),
        road_speed_kmh(["Freeway", "Freeway Onramp", "Vehicle"]),
        road_speed_kmh(["City", "Vehicle", "Vehicle Density 3"]),
        road_speed_kmh(["City", "Vehicle", "Vehicle Density 0"]),
    ) != (80.0, 50.0, 50.0, 30.0):
        fails.append("road_speed_kmh mapping mismatch")

    # Co-parallel same-direction lanes (Left -> Right, no OppositeDirection /
    # Splitting / Merging) must group into one multi-lane road with exact
    # per-lane widths, junction lane_links [-1,-1]/[-2,-1], and connecting
    # road successor lane ids [-1]/[-2].
    ml_doc = {
        "source": "selftest-multilane",
        "zone_graphs": [
            {
                "actor": "zg",
                "lanes": [
                    # 2-lane approach (lane 0 left 350 cm at y=0, lane 1 right 400 cm at y=+375 cm)
                    {
                        "index": 0,
                        "width_cm": 350.0,
                        "tags": ["Vehicle"],
                        "points": [
                            {"pos": [0, 0, 0], "tangent": [1, 0, 0]},
                            {"pos": [2000, 0, 0], "tangent": [1, 0, 0]},
                        ],
                        "links": [
                            {"dest": 1, "type": "Adjacent", "flags": ["Right"]},
                            {"dest": 2, "type": "Outgoing", "flags": []},
                        ],
                    },
                    {
                        "index": 1,
                        "width_cm": 400.0,
                        "tags": ["Vehicle"],
                        "points": [
                            {"pos": [0, 375, 0], "tangent": [1, 0, 0]},
                            {"pos": [2000, 375, 0], "tangent": [1, 0, 0]},
                        ],
                        "links": [
                            {"dest": 0, "type": "Adjacent", "flags": ["Left"]},
                            {"dest": 3, "type": "Outgoing", "flags": []},
                        ],
                    },
                    # 2 connecting lanes inside the junction
                    {
                        "index": 2,
                        "width_cm": 350.0,
                        "tags": ["Vehicle", "Intersection"],
                        "points": [
                            {"pos": [2000, 0, 0], "tangent": [1, 0, 0]},
                            {"pos": [3000, 0, 0], "tangent": [1, 0, 0]},
                        ],
                        "links": [
                            {"dest": 0, "type": "Incoming", "flags": []},
                            {"dest": 4, "type": "Outgoing", "flags": []},
                            {"dest": 3, "type": "Adjacent", "flags": ["Right"]},
                        ],
                    },
                    {
                        "index": 3,
                        "width_cm": 400.0,
                        "tags": ["Vehicle", "Intersection"],
                        "points": [
                            {"pos": [2000, 375, 0], "tangent": [1, 0, 0]},
                            {"pos": [3000, 375, 0], "tangent": [1, 0, 0]},
                        ],
                        "links": [
                            {"dest": 1, "type": "Incoming", "flags": []},
                            {"dest": 5, "type": "Outgoing", "flags": []},
                            {"dest": 2, "type": "Adjacent", "flags": ["Left"]},
                        ],
                    },
                    # 2-lane exit road
                    {
                        "index": 4,
                        "width_cm": 350.0,
                        "tags": ["Vehicle"],
                        "points": [
                            {"pos": [3000, 0, 0], "tangent": [1, 0, 0]},
                            {"pos": [5000, 0, 0], "tangent": [1, 0, 0]},
                        ],
                        "links": [
                            {"dest": 5, "type": "Adjacent", "flags": ["Right"]},
                            {"dest": 2, "type": "Incoming", "flags": []},
                        ],
                    },
                    {
                        "index": 5,
                        "width_cm": 400.0,
                        "tags": ["Vehicle"],
                        "points": [
                            {"pos": [3000, 375, 0], "tangent": [1, 0, 0]},
                            {"pos": [5000, 375, 0], "tangent": [1, 0, 0]},
                        ],
                        "links": [
                            {"dest": 4, "type": "Adjacent", "flags": ["Left"]},
                            {"dest": 3, "type": "Incoming", "flags": []},
                        ],
                    },
                ],
            }
        ],
    }
    ml = convert(ml_doc)
    ml_by_id = {r["id"]: r for r in ml["roads"]}
    if sorted(ml_by_id) != ["zg_l0", "zg_l2", "zg_l3", "zg_l4"]:
        fails.append(
            f"multilane expected ['zg_l0', 'zg_l2', 'zg_l3', 'zg_l4'], got {sorted(ml_by_id)}"
        )
    else:
        if ml_by_id["zg_l0"]["lane_count"] != 2 or ml_by_id["zg_l0"][
            "lane_widths_cm"
        ] != [350.0, 400.0]:
            fails.append(f"zg_l0 expected 2 lanes [350, 400], got {ml_by_id['zg_l0']}")
        if ml_by_id["zg_l2"]["lane_pred_ids"] != [-1] or ml_by_id["zg_l2"][
            "lane_succ_ids"
        ] != [-1]:
            fails.append(f"zg_l2 expected pred [-1] succ [-1], got {ml_by_id['zg_l2']}")
        if ml_by_id["zg_l3"]["lane_pred_ids"] != [-2] or ml_by_id["zg_l3"][
            "lane_succ_ids"
        ] != [-2]:
            fails.append(f"zg_l3 expected pred [-2] succ [-2], got {ml_by_id['zg_l3']}")

    fails.extend(_pocket_selftests())
    fails.extend(_branch_selftests())
    fails.extend(_fix_selftests())
    fails.extend(_geometry_repair_selftests())

    if fails:
        print("SELFTEST FAILED")
        for f in fails:
            print("  -", f)
        return 1
    print(
        f"selftest passed - opposite-direction lanes separated, parallel lanes grouped "
        f"({ml['_stats'].get('multilane_roads', 0)} multi-lane roads), "
        f"links resolve, sidewalk dropped, pockets (left, right, taper, junction, fork) and branch junctions (fork, merge, grouped exit lanes, merging cut) verified"
    )
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[1])
    ap.add_argument("input", nargs="?", help="zonegraph.json from the commandlet")
    ap.add_argument("-o", "--output", default="roadnetwork.json")
    ap.add_argument(
        "--keep-sidewalks",
        action="store_true",
        help="emit pedestrian-only lane groups as roads too",
    )
    ap.add_argument(
        "--single-lane-roads",
        action="store_true",
        help="emit one OpenDRIVE road per ZoneGraph lane without parallel grouping",
    )
    ap.add_argument(
        "--no-pockets",
        action="store_true",
        help="keep turn-pocket flares and ramp tapers as separate 1-lane roads "
        "(the behaviour before pockets existed)",
    )
    ap.add_argument(
        "--no-branches",
        action="store_true",
        help="keep forks, merges, diverging continuations and merging lanes as "
        "plain road links (pockets stay on); implied by --no-pockets",
    )
    ap.add_argument(
        "--pocket-report",
        metavar="JSON",
        help="write every flare candidate that stayed a separate road, with the reason",
    )
    ap.add_argument(
        "--lane-corrections",
        metavar="JSON",
        help="apply local lane corrections before converting the ZoneGraph",
    )
    ap.add_argument(
        "--no-fix-ramp-crosswalks",
        action="store_true",
        help="keep raw ZoneGraph crosswalk positions at street-level freeway ramp mouths",
    )
    ap.add_argument(
        "--no-fix-median-turns",
        action="store_true",
        help="keep raw ZoneGraph turning splines beside divided-road raised medians",
    )
    ap.add_argument("--selftest", action="store_true")
    args = ap.parse_args()

    if args.selftest:
        return selftest()
    if not args.input:
        ap.error("input JSON required (or pass --selftest)")

    doc = load_json_any(args.input)
    if args.lane_corrections:
        try:
            apply_lane_corrections(doc, load_json_any(args.lane_corrections))
        except (KeyError, TypeError, ValueError) as error:
            ap.error(f"invalid lane corrections: {error}")

    rejects: list = []
    out = convert(
        doc,
        keep_sidewalks=args.keep_sidewalks,
        pocket_rejects=rejects,
        single_lane_roads=args.single_lane_roads,
        pockets=not args.no_pockets,
        branches=not (args.no_pockets or args.no_branches),
        fix_ramp_crosswalks=not args.no_fix_ramp_crosswalks,
        fix_median_turns=not args.no_fix_median_turns,
    )
    with open(args.output, "w", encoding="utf-8") as fh:
        json.dump(out, fh, indent=1)

    if args.pocket_report:
        with open(args.pocket_report, "w", encoding="utf-8") as fh:
            json.dump(rejects, fh, indent=1)
    s = out["_stats"]
    print(f"wrote {args.output}")
    print(f"  roads     : {len(out['roads'])}")
    print(f"  junctions : {len(out['junctions'])}")
    if not (args.no_pockets or args.no_branches or args.single_lane_roads):
        s.setdefault("branch_retry_fallback", 0)
    for k, v in sorted(s.items()):
        print(f"  {k:<24}: {v}")
    if s.get("branch_retry_fallback"):
        print(
            f"WARNING: {s['branch_retry_fallback']} zone graph(s) still needed a regrouping "
            "retry after the last attempt and were converted without branch junctions: "
            "their forks and merges are plain road links.",
            file=sys.stderr,
        )
    if not out["junctions"]:
        print(
            "NOTE: no junctions found. If the level really has intersections, check that "
            "lanes carry the 'Intersection' tag in the raw dump.",
            file=sys.stderr,
        )
    return 0


if __name__ == "__main__":
    sys.exit(main())
