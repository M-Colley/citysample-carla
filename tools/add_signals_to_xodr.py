#!/usr/bin/env python3
"""
add_signals_to_xodr.py - give an extracted City Sample network real traffic lights.

    python tools/masstraffic_lights_to_json.py "<CitySample>/Content/AI/Traffic/TrafficLights/CitySampleSmallCityTrafficLights.uasset" -o lights.json
    python tools/add_signals_to_xodr.py SmallCity.xodr lights.json -o SmallCity-signals.xodr
    python tools/add_signals_to_xodr.py --selftest

The extracted network has correct geometry and topology but no signals at all,
so CARLA registers zero traffic lights and its traffic manager drives all 172
junctions uncontrolled. Epic's signal layout is not in the ZoneGraph; it lives
in a separate data asset that masstraffic_lights_to_json.py reads.

This works on a finished .xodr rather than inside the converter, so it needs no
Unreal export and no rebuild, and it can be re-run against a network you already
deployed.

WHAT CARLA ACTUALLY REQUIRES (all verified against the 0.10 source, because
several plausible-looking encodings silently produce nothing):

  * type="1000001"          SignalType::IsTrafficLight matches a fixed list.
  * explicit <validity>     MapBuilder::RemoveZeroLaneValiditySignalReferences
                            DELETES any signal reference whose validities are
                            all fromLane="0" toLane="0" - which is what most
                            stock towns write. They get away with it because
                            their lights are hand-placed actors that
                            SpawnTrafficLights adopts; a generated map has no
                            such actors, so 0/0 means no lights at all.
  * negative lane ids       UTrafficLightComponent::InitializeSign builds the
                            trigger box from the validities, and for lane < 0
                            places it BEFORE the signal - correct for the +s
                            travel direction of right-hand lanes.
  * orientation="-"         MapBuilder::GenerateDefaultValiditiesForSignalReferences
                            maps SignalOrientation::Negative onto negative
                            lanes, so "-" is what CARLA means by "governs the
                            right-hand carriageway". "negative" is not accepted:
                            RoadInfoSignal::GetOrientation compares the literal
                            "+" and "-".
  * <controller> + a
    <controller> reference  ATrafficLightGroup is keyed by JUNCTION and cycles
    inside <junction>       its controllers one at a time. So a phase == a
                            controller, and opposing approaches must share one
                            or they would go green together. The junction-side
                            reference is what JunctionParser turns into
                            AddJunctionController; without it SpawnTrafficLights
                            logs "No junctions in controller".
"""

from __future__ import annotations

import argparse
import itertools
import json
import math
import re
import sys
import xml.etree.ElementTree as ET
from collections import defaultdict

CM_TO_M = 0.01

# Stop line a little back from the junction edge, and the pole clear of the kerb.
STOPLINE_SETBACK_M = 2.0
POLE_CLEAR_M = 1.8

# Epic binds a light to an intersection side by nearest midpoint. Our road ends
# sit on those same side midpoints, so the same test works here. Generous
# enough to absorb the cm->m rounding, tight enough not to cross a junction.
MATCH_RADIUS_M = 6.0

# Parallel lanes are separate roads in this network; ends this close together
# with the same heading are the same physical approach.
SIDE_RADIUS_M = 8.0

# How far an unclaimed lane's end may be from a side's host lane and still be
# taken as part of that approach when completing a junction: a whole carriageway
# of one direction, four lanes and a median, fits inside it.
SIDE_JOIN_M = 2 * SIDE_RADIUS_M

SIGNAL_TYPE = "1000001"  # CARLA: SignalType::IsTrafficLight

# A junction with no traffic light is a STOP-SIGN junction, and that is Epic's
# own rule rather than a guess of ours. MassTraffic derives
# FMassTrafficIntersectionDetail::bHasTrafficLights from whether a light was
# found near the intersection
# (MassTrafficIntersections.cpp:397 `bHasTrafficLights |=
# (NearestTrafficLightDetailIndex != INDEX_NONE)`), and everything downstream
# branches on it - MassTrafficIntersectionSpawnDataGenerator.cpp even labels the
# other branch "4WAYSTOPSIGN". So the junctions that took no light here are the
# ones Epic drives as stop-sign intersections, and emitting a stop sign on each
# approach reproduces the behaviour rather than inventing it.
#
# CARLA already knows this type: ATrafficLightManager maps SignalType::StopSign
# to a stop-sign actor with a UStopSignComponent trigger volume, so these become
# real traffic.stop actors the client can query.
YIELD_SIGN_TYPE = "205"  # CARLA: SignalType::YieldSign
STOP_SIGN_TYPE = "206"  # CARLA: SignalType::StopSign
SPEED_LIMIT_TYPE = "274"  # CARLA: SignalType::MaximumSpeed
MOUNT_HEIGHT_M = 5.5
SIGN_MOUNT_HEIGHT_M = 2.2


def odr_to_ue(x: float, y: float) -> tuple[float, float]:
    """OpenDRIVE metres -> Unreal centimetres. Inverse of the converter's
    ue_to_odr: (x*0.01, -y*0.01). The light asset is authored in UE space."""
    return (x / CM_TO_M, -y / CM_TO_M)


def geom_end(g: ET.Element) -> tuple[float, float, float]:
    """End point and heading of one <geometry>, in OpenDRIVE metres/radians."""
    x0, y0 = float(g.get("x")), float(g.get("y"))
    hdg = float(g.get("hdg"))
    pp = g.find("paramPoly3")
    if pp is None:
        L = float(g.get("length", 0.0))
        return (x0 + L * math.cos(hdg), y0 + L * math.sin(hdg), hdg)
    bu, cu, du = (float(pp.get(k)) for k in ("bU", "cU", "dU"))
    bv, cv, dv = (float(pp.get(k)) for k in ("bV", "cV", "dV"))
    u, v = bu + cu + du, bv + cv + dv  # t = 1
    dudt, dvdt = bu + 2 * cu + 3 * du, bv + 2 * cv + 3 * dv
    cos_h, sin_h = math.cos(hdg), math.sin(hdg)
    return (
        x0 + u * cos_h - v * sin_h,
        y0 + u * sin_h + v * cos_h,
        hdg + math.atan2(dvdt, dudt),
    )


def geom_start(g: ET.Element) -> tuple[float, float, float]:
    return (float(g.get("x")), float(g.get("y")), float(g.get("hdg")))


def geom_at_local(g: ET.Element, ds: float) -> tuple[float, float, float]:
    """Point and heading `ds` metres along one <geometry>, matching LibCarla's
    chord-length paramPoly3 table."""
    x0, y0 = float(g.get("x")), float(g.get("y"))
    hdg = float(g.get("hdg"))
    length = max(0.0, float(g.get("length", 0.0)))
    ds = max(0.0, min(length, ds))
    cos_h, sin_h = math.cos(hdg), math.sin(hdg)
    pp = g.find("paramPoly3")
    if pp is None or length <= 1e-9:
        return (x0 + ds * cos_h, y0 + ds * sin_h, hdg)
    bu, cu, du = (float(pp.get(k)) for k in ("bU", "cU", "dU"))
    bv, cv, dv = (float(pp.get(k)) for k in ("bV", "cV", "dV"))
    n = max(int(float(f"{length:.6f}") / 0.5), 5)
    s, prev = 0.0, None
    for i in range(n + 1):
        p = i / n
        cur = (
            ((du * p + cu) * p + bu) * p,
            ((dv * p + cv) * p + bv) * p,
            (3.0 * du * p + 2.0 * cu) * p + bu,
            (3.0 * dv * p + 2.0 * cv) * p + bv,
        )
        if prev is not None:
            seg = math.hypot(cur[0] - prev[0], cur[1] - prev[1])
            if s + seg >= ds or i == n:
                k = min(1.0, max(0.0, (ds - s) / seg)) if seg > 1e-12 else 0.0
                u, v, tu, tv = (a + k * (b - a) for a, b in zip(prev, cur))
                return (
                    x0 + u * cos_h - v * sin_h,
                    y0 + u * sin_h + v * cos_h,
                    hdg + math.atan2(tv, tu),
                )
            s += seg
        prev = cur
    return (x0, y0, hdg)


def road_point_at_s(road: ET.Element, s_target: float) -> tuple[float, float, float]:
    """Reference-line (x, y, hdg) at `s_target` along `road`."""
    geoms = road.findall("planView/geometry")
    if not geoms:
        return (0.0, 0.0, 0.0)
    chosen = geoms[0]
    for g in geoms:
        if float(g.get("s", 0.0)) <= s_target + 1e-9:
            chosen = g
        else:
            break
    return geom_at_local(chosen, s_target - float(chosen.get("s", 0.0)))


def elevation_records(road: ET.Element) -> list[ET.Element]:
    """The road's elevationProfile records, in increasing s."""
    return road.findall("elevationProfile/elevation")


def elevation_at(records: list[ET.Element], s_target: float) -> float:
    """Reference-line height (m) at `s_target` from `elevation_records`, 0 without any."""
    z = 0.0
    for el in records:
        s0 = float(el.get("s", 0.0))
        if s0 > s_target + 1e-9:
            break
        z = _cubic(el, s_target - s0)
    return z


def road_elevation_at_s(road: ET.Element, s_target: float) -> float:
    """Reference-line height (m) at `s_target` along `road`."""
    return elevation_at(elevation_records(road), s_target)


def odr_lateral_point(
    rx: float, ry: float, rhdg: float, t: float
) -> tuple[float, float]:
    """World (x, y) in OpenDRIVE metres at lateral offset `t` (+left, -right),
    matching MapBuilder::ComputeSignalTransform + DirectedPoint::ApplyLateralOffset."""
    return (rx - t * math.sin(rhdg), ry + t * math.cos(rhdg))


def _cubic(el: ET.Element, ds: float) -> float:
    """Value of an OpenDRIVE a + b*ds + c*ds^2 + d*ds^3 record."""
    a, b, c, d = (float(el.get(k, 0.0)) for k in "abcd")
    return a + ds * (b + ds * (c + ds * d))


def road_lane_state(
    road: ET.Element, s: float
) -> tuple[float, int, list[float], list[float]]:
    """Carriageway at road position `s`: (laneOffset, number of driving right
    lanes, widths of the driving right lanes with a width record, widths of the
    driving left lanes with one).

    A road with pockets has several laneSections and cubic widths and offsets
    (roadnetwork_to_xodr.emit_pocket_lanes), so which lanes exist, and how wide
    they are, depends on s. For a plain road this returns what reading the
    first laneSection's `a` coefficients returned before.
    """
    lanes = road.find("lanes")
    if lanes is None:
        return 0.0, 0, [], []
    secs = lanes.findall("laneSection")
    if not secs:
        return 0.0, 0, [], []
    sec = secs[0]
    for cand in secs:
        if float(cand.get("s", 0.0)) <= s + 1e-6:
            sec = cand
    s_sec = float(sec.get("s", 0.0))

    def width_at(lane: ET.Element) -> float | None:
        recs = lane.findall("width")
        if not recs:
            return None
        rec = recs[0]
        for r in recs:
            if s_sec + float(r.get("sOffset", 0.0)) <= s + 1e-6:
                rec = r
        return _cubic(rec, max(0.0, s - s_sec - float(rec.get("sOffset", 0.0))))

    offs = lanes.findall("laneOffset")
    lo = 0.0
    if offs:
        rec = offs[0]
        for o in offs:
            if float(o.get("s", 0.0)) <= s + 1e-6:
                rec = o
        lo = _cubic(rec, max(0.0, s - float(rec.get("s", 0.0))))
    right = [l for l in sec.findall("right/lane") if l.get("type") == "driving"]
    left = [l for l in sec.findall("left/lane") if l.get("type") == "driving"]
    return (
        lo,
        len(right),
        [w for w in map(width_at, right) if w is not None],
        [w for w in map(width_at, left) if w is not None],
    )


def constant_carriageway(road: ET.Element) -> bool:
    """True if the road's lanes and laneOffset do not change along s: one
    laneSection, at most one laneOffset record and one width record per lane,
    each with b = c = d = 0. A pocket road fails this even with one section,
    because its pocket lane's width is a cubic."""
    lanes = road.find("lanes")
    if lanes is None:
        return True
    secs = lanes.findall("laneSection")
    recs = lanes.findall("laneOffset")
    if len(secs) > 1 or len(recs) > 1:
        return False
    for sec in secs:
        for lane in sec.findall("left/lane") + sec.findall("right/lane"):
            ws = lane.findall("width")
            if len(ws) > 1:
                return False
            recs += ws
    return all(float(r.get(k, 0.0)) == 0.0 for r in recs for k in "bcd")


class RoadSurfaceGrid:
    """Spatial index of all driving-lane carriageways in the OpenDRIVE file so a
    spawned signal or stop-sign pole is never placed on any road surface.

    Each piece keeps its reference-line heights. Given the pole's ground height,
    min_clearance ignores carriageways more than LEVEL_M above or below it, so a
    freeway viaduct over the kerb does not push a pole away from its road."""

    CELL_M = 15.0
    LEVEL_M = 4.5

    def __init__(self, root: ET.Element):
        self.grid: dict[tuple[int, int], list[tuple[float, ...]]] = defaultdict(list)
        cell = self.CELL_M
        for road in root.findall("road"):
            if road.find("lanes/laneSection") is None:
                continue
            if not constant_carriageway(road):
                self._add_varying_road(road)
                continue
            lo, _, rw, lw = road_lane_state(road, 0.0)
            right_w, left_w = sum(rw), sum(lw)
            if right_w + left_w <= 0.0:
                continue
            t_mid = lo + 0.5 * (left_w - right_w)
            hw = 0.5 * (left_w + right_w)
            elev = elevation_records(road)
            pts: list[tuple[float, float, float]] = []
            for g in road.findall("planView/geometry"):
                glen = max(0.0, float(g.get("length", 0.0)))
                g_s = float(g.get("s", 0.0))
                steps = max(1, int(math.ceil(glen / 2.5)))
                start_k = 0 if not pts else 1
                for k in range(start_k, steps + 1):
                    rx, ry, rhdg = geom_at_local(g, glen * k / steps)
                    pts.append(
                        (
                            *odr_lateral_point(rx, ry, rhdg, t_mid),
                            elevation_at(elev, g_s + glen * k / steps),
                        )
                    )
            for (x0, y0, z0), (x1, y1, z1) in zip(pts, pts[1:]):
                pad = hw + 3.0
                c0x = int(math.floor((min(x0, x1) - pad) / cell))
                c1x = int(math.floor((max(x0, x1) + pad) / cell))
                c0y = int(math.floor((min(y0, y1) - pad) / cell))
                c1y = int(math.floor((max(y0, y1) + pad) / cell))
                seg = (x0, y0, x1, y1, hw, z0, z1)
                for cx in range(c0x, c1x + 1):
                    for cy in range(c0y, c1y + 1):
                        self.grid[(cx, cy)].append(seg)

    def _add_varying_road(self, road: ET.Element) -> None:
        """Roads with pockets: the carriageway changes along s, so sample it
        every 2.5 m and store each piece with its own centre line and half
        width (the wider of its two ends)."""
        cell = self.CELL_M
        length = float(road.get("length", 0.0))
        n = max(1, math.ceil(length / 2.5))
        elev = elevation_records(road)
        pts = []
        for k in range(n + 1):
            sk = length * k / n
            lo, _, rw, lw = road_lane_state(road, sk)
            if sum(rw) + sum(lw) <= 0.0:
                pts.append(None)
                continue
            rx, ry, rhdg = road_point_at_s(road, sk)
            x, y = odr_lateral_point(rx, ry, rhdg, lo + 0.5 * (sum(lw) - sum(rw)))
            pts.append((x, y, 0.5 * (sum(lw) + sum(rw)), elevation_at(elev, sk)))
        for a, b in itertools.pairwise(pts):
            if a is None or b is None:
                continue
            hw = max(a[2], b[2])
            pad = hw + 3.0
            c0x = math.floor((min(a[0], b[0]) - pad) / cell)
            c1x = math.floor((max(a[0], b[0]) + pad) / cell)
            c0y = math.floor((min(a[1], b[1]) - pad) / cell)
            c1y = math.floor((max(a[1], b[1]) + pad) / cell)
            seg = (a[0], a[1], b[0], b[1], hw, a[3], b[3])
            for cx in range(c0x, c1x + 1):
                for cy in range(c0y, c1y + 1):
                    self.grid[(cx, cy)].append(seg)

    def min_clearance(self, px: float, py: float, pz: float | None = None) -> float:
        """Signed distance outside the nearest driving lane (> 0 means clear of all lanes).
        With the ground height `pz`, only lanes within LEVEL_M of it count."""
        cell = self.CELL_M
        best = float("inf")
        for seg in self.grid.get(
            (int(math.floor(px / cell)), int(math.floor(py / cell))), ()
        ):
            x0, y0, x1, y1, hw, z0, z1 = seg
            dx, dy = x1 - x0, y1 - y0
            dd = dx * dx + dy * dy
            mu = (
                0.0
                if dd <= 1e-12
                else max(0.0, min(1.0, ((px - x0) * dx + (py - y0) * dy) / dd))
            )
            if pz is not None and abs(z0 + mu * (z1 - z0) - pz) > self.LEVEL_M:
                continue
            dist = math.hypot(px - (x0 + mu * dx), py - (y0 + mu * dy)) - hw
            best = min(best, dist)
        return best


def pick_curbside_host(
    members: list[Approach], ref_hdg: float | None = None
) -> Approach:
    """Choose the rightmost lane of an approach side (closest to the right kerb).

    Under the one-road-per-lane export, build_sides matches Epic's
    controlled_side_midpoint, which sits near the MIDDLE of a multi-lane
    approach. Using that middle lane as `host` placed the signal pole 3.8 m to
    its right - straight into the adjacent driving lane. Picking the rightmost
    member puts the pole outboard of the outer kerb while inner lanes keep
    trigger boxes via <signalReference>."""
    if len(members) <= 1:
        return members[0]
    hdg = members[0].hdg if ref_hdg is None else ref_hdg
    sin_h, cos_h = math.sin(hdg), math.cos(hdg)

    def signed_left_t(a: Approach) -> float:
        s_pos = max(0.0, a.length - STOPLINE_SETBACK_M)
        rx, ry, _ = road_point_at_s(a.road, s_pos)
        # Signed projection onto left normal (-sin hdg, +cos hdg): most negative is rightmost.
        return -rx * sin_h + ry * cos_h + (a.lane_offset - a.right_width)

    return min(members, key=signed_left_t)


def clear_curb_pose(
    host: Approach,
    surface_grid: RoadSurfaceGrid | None,
    min_margin: float = 0.8,
    max_extra_m: float = 42.0,
) -> tuple[float, float]:
    """Return `(s_pos, t)` on `host` that places the pole off every driving lane.

    Tries the standard 2 m stop-line setback first (marching rightward past any
    parallel/slip lane), then steps slightly further back from skewed corners
    where an acute cross-street flares over the 2 m mark."""
    s_default = max(0.0, host.length - STOPLINE_SETBACK_M)
    t_base = host.lane_offset - host.right_width - POLE_CLEAR_M
    if surface_grid is None:
        return (s_default, t_base)

    steps = int(round(max_extra_m / 0.5))
    best_pose = (s_default, t_base)
    rx0, ry0, rhdg0 = road_point_at_s(host.road, s_default)
    best_clear = surface_grid.min_clearance(
        *odr_lateral_point(rx0, ry0, rhdg0, t_base),
        road_elevation_at_s(host.road, s_default),
    )
    if best_clear >= min_margin:
        return best_pose

    setbacks = [STOPLINE_SETBACK_M, 4.0, 6.0, 8.0, 10.0, 14.0, 18.0, 24.0]
    for back in setbacks:
        if host.length > 1.0 and back > host.length - 0.5 and back > STOPLINE_SETBACK_M:
            s_cand = 0.5
        else:
            s_cand = max(0.0, host.length - back)
        rx, ry, rhdg = road_point_at_s(host.road, s_cand)
        z = road_elevation_at_s(host.road, s_cand)
        for k in range(steps + 1):
            cand_t = t_base - 0.5 * k
            clr = surface_grid.min_clearance(
                *odr_lateral_point(rx, ry, rhdg, cand_t), z
            )
            if clr >= min_margin:
                return (s_cand, cand_t)
            if clr > best_clear:
                best_clear = clr
                best_pose = (s_cand, cand_t)

    # Last-resort fallback: median / left kerb if the entire right side is paved.
    t_left_base = host.lane_offset + POLE_CLEAR_M
    for back in setbacks:
        s_cand = max(0.0, host.length - back)
        rx, ry, rhdg = road_point_at_s(host.road, s_cand)
        z = road_elevation_at_s(host.road, s_cand)
        for k in range(steps + 1):
            cand_t = t_left_base + 0.5 * k
            clr = surface_grid.min_clearance(
                *odr_lateral_point(rx, ry, rhdg, cand_t), z
            )
            if clr >= min_margin:
                return (s_cand, cand_t)
            if clr > best_clear:
                best_clear = clr
                best_pose = (s_cand, cand_t)
    return best_pose


class Approach:
    """One road arriving at a junction, at whichever end links to it."""

    __slots__ = (
        "at_end",
        "hdg",
        "junction",
        "lane_offset",
        "lane_width",
        "length",
        "n_lanes",
        "right_width",
        "road",
        "road_id",
        "x",
        "y",
    )

    def __init__(
        self,
        road,
        road_id,
        junction,
        at_end,
        x,
        y,
        hdg,
        length,
        n_lanes,
        lane_offset,
        lane_width,
        right_width=None,
    ):
        self.road = road
        self.road_id = road_id
        self.junction = junction
        self.at_end = at_end
        self.x, self.y, self.hdg = x, y, hdg
        self.length = length
        self.n_lanes = n_lanes
        self.lane_offset = lane_offset
        self.lane_width = lane_width
        self.right_width = (
            (n_lanes * lane_width) if right_width is None else right_width
        )


def synthetic_junctions(root: ET.Element) -> dict[str, str]:
    """{junction id: 'fk' | 'mg' | 'br'} for the junctions that
    zonegraph_to_roadnetwork.py adds where lanes fork (fk), merge (mg) or
    mix both (br) outside a real intersection. Their <junction name> ends in
    _fk<N>, _mg<N> or _br<N>. They carry no light and no stop sign: a fork has
    no conflicting traffic, a merge may only get the yield below."""
    out = {}
    for j in root.findall("junction"):
        m = re.search(r"_(fk|mg|br)\d+$", j.get("name", ""))
        if m:
            out[j.get("id")] = m.group(1)
    return out


def collect_approaches(root: ET.Element) -> list[Approach]:
    """Every ordinary road end that meets a junction.

    Right-hand lanes travel in +s, so a vehicle LEAVES a road at its successor.
    Only that end is an approach; the predecessor end is where traffic arrives
    from the junction and must not carry a stop line.
    """
    out = []
    for road in root.findall("road"):
        if road.get("junction", "-1") != "-1":
            continue  # connecting road
        geoms = road.findall("planView/geometry")
        if not geoms:
            continue
        length = float(road.get("length", 0.0))

        # The carriageway AT the end that meets the junction: a road with a
        # pocket has a different lane count there than at its start.
        lane_offset, n_driving, widths, _ = road_lane_state(road, length)
        if not n_driving:
            continue
        lane_width = widths[0] if widths else 4.0
        right_width = sum(widths) if widths else (n_driving * lane_width)

        succ = road.find("link/successor")
        if succ is not None and succ.get("elementType") == "junction":
            x, y, hdg = geom_end(geoms[-1])
            out.append(
                Approach(
                    road,
                    road.get("id"),
                    succ.get("elementId"),
                    True,
                    x,
                    y,
                    hdg,
                    length,
                    n_driving,
                    lane_offset,
                    lane_width,
                    right_width,
                )
            )
    return out


def build_sides(approaches, lights):
    """Bind Epic's authored lights onto our approach roads.

    Returns {junction_id: [side, ...]} where a side is a dict with the host
    road, its co-located parallel neighbours, and the mean heading.
    """
    # Grid index so this is not 358 x 2000 distance evaluations.
    cell = 25.0
    grid = defaultdict(list)
    for a in approaches:
        ux, uy = odr_to_ue(a.x, a.y)
        grid[(int(ux // (cell / CM_TO_M)), int(uy // (cell / CM_TO_M)))].append(
            (ux, uy, a)
        )

    def near(ux, uy, radius_m):
        r_cm = radius_m / CM_TO_M
        cx, cy = int(ux // (cell / CM_TO_M)), int(uy // (cell / CM_TO_M))
        found = []
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                for px, py, a in grid.get((cx + dx, cy + dy), ()):
                    d = math.hypot(px - ux, py - uy)
                    if d <= r_cm:
                        found.append((d, a))
        found.sort(key=lambda t: t[0])
        return found

    by_junction = defaultdict(list)
    used = set()
    matched = 0
    for li in lights:
        mx, my, _ = li["controlled_side_midpoint"]
        hits = near(mx, my, MATCH_RADIUS_M)
        if not hits:
            continue
        matched += 1
        host = hits[0][1]
        if host.road_id in used:
            continue  # side already emitted
        # Never a road another side already governs. Two lights whose
        # midpoints lie within SIDE_RADIUS_M of each other would otherwise both
        # claim the lanes between them, and a lane under two signals - in two
        # different phases - stops for one while the other says go.
        members = [
            a
            for _, a in near(mx, my, SIDE_RADIUS_M)
            if a.junction == host.junction
            and a.road_id not in used
            and abs(_ang_diff(a.hdg, host.hdg)) < math.radians(25)
        ]
        members = members or [host]
        for m in members:
            used.add(m.road_id)
        curb_host = pick_curbside_host(members, host.hdg)
        by_junction[host.junction].append(
            {
                "host": curb_host,
                "members": members,
                "hdg": host.hdg,
                "type_index": li["type_index"],
            }
        )
    return by_junction, matched


def complete_sides(approaches, by_junction):
    """Give every approach to a signalised junction a light.

    Lights bind to approaches near one of Epic's authored lights, so a lane can
    be left over at a junction that does have lights: the outer lane of a wide
    approach, beyond SIDE_RADIUS_M of the light's midpoint, or a whole side
    Epic gave no pole of its own (4 of Small City's signalised junctions came
    out with a single light). Such a lane got neither a light nor a stop sign,
    and TrafficLightStage routes vehicles on it through as if the junction were
    unsignalised - into crossing traffic that has green. MassTraffic itself
    runs the whole intersection on its light cycle once any side has a light
    (bHasTrafficLights is per intersection).

    A leftover lane joins an existing side that runs the same way, as a
    reference to that side's light; otherwise it starts a side of its own,
    which phase_of then puts in a phase by heading like any other. Returns
    (lanes joined to an existing side, sides added).
    """
    claimed = {
        m.road_id
        for sides in by_junction.values()
        for side in sides
        for m in side["members"]
    }
    leftover = defaultdict(list)
    for a in approaches:
        if a.junction in by_junction and a.road_id not in claimed:
            leftover[a.junction].append(a)

    joined = added = 0
    same_way = math.radians(25)
    for jid, lanes in leftover.items():
        sides = by_junction[jid]
        for a in sorted(lanes, key=lambda a: int(a.road_id)):
            if a.road_id in claimed:
                continue
            near = [
                (math.hypot(a.x - s["host"].x, a.y - s["host"].y), i)
                for i, s in enumerate(sides)
                if abs(_ang_diff(a.hdg, s["host"].hdg)) < same_way
            ]
            near = [(d, i) for d, i in near if d <= SIDE_JOIN_M]
            if near:
                side = sides[min(near)[1]]
                side["members"].append(a)
                side["host"] = pick_curbside_host(side["members"], side["hdg"])
                claimed.add(a.road_id)
                joined += 1
                continue
            members = [
                b
                for b in lanes
                if b.road_id not in claimed
                and abs(_ang_diff(b.hdg, a.hdg)) < same_way
                and math.hypot(b.x - a.x, b.y - a.y) <= SIDE_RADIUS_M
            ]
            claimed.update(m.road_id for m in members)
            sides.append(
                {
                    "host": pick_curbside_host(members, a.hdg),
                    "members": members,
                    "hdg": a.hdg,
                    "type_index": None,
                }
            )
            added += 1
    return joined, added


def _ang_diff(a: float, b: float) -> float:
    d = (a - b) % (2 * math.pi)
    return d - 2 * math.pi if d > math.pi else d


def phase_of(sides) -> dict:
    """Assign each approach side of a signalised junction to a controller phase.

    Truly opposing arms (~180 deg apart, within 35 deg) share a phase so
    through-corridors run together, while converging skewed arms (such as a
    39-55 deg T-stem meeting a diagonal boulevard at Small City junctions
    10057, 10078, and 10137) receive separate phases instead of collapsing all
    three arms into a single permanent-green controller."""
    n = len(sides)
    if n == 0:
        return {}
    if n == 1:
        return {0: 0}

    opp_tol = math.radians(35)
    same_tol = math.radians(22)
    out: dict[int, int] = {}
    next_phase = 0

    for i in range(n):
        if i in out:
            continue
        ph = next_phase
        next_phase += 1
        out[i] = ph
        hdg_i = sides[i]["hdg"]

        # Group co-directional split carriageways and the best ~180 deg opposing arm.
        best_opp = None
        best_opp_err = opp_tol
        for j in range(i + 1, n):
            if j in out:
                continue
            diff = abs(_ang_diff(sides[j]["hdg"], hdg_i))
            if diff <= same_tol:
                out[j] = ph
            else:
                opp_err = abs(diff - math.pi)
                if opp_err <= best_opp_err:
                    best_opp_err = opp_err
                    best_opp = j
        if best_opp is not None:
            out[best_opp] = ph
            hdg_opp = sides[best_opp]["hdg"]
            for k in range(i + 1, n):
                if (
                    k not in out
                    and abs(_ang_diff(sides[k]["hdg"], hdg_opp)) <= same_tol
                ):
                    out[k] = ph

    return out


def group_approach_sides(approaches_for_junction: list[Approach]) -> list[dict]:
    """Cluster co-located parallel approach lanes of one junction into sides,
    with each side's `host` set to the rightmost (kerbside) lane.

    Two lanes belong to the same carriageway iff they share the same road speed
    class and stay parallel upstream (preventing an acute on-ramp or slip lane
    from collapsing into the mainline carriageway at the merge nose)."""
    same_way = math.radians(18)

    def same_carriageway(a: Approach, b: Approach) -> bool:
        if road_speed_info(a.road) != road_speed_info(b.road):
            return False
        if abs(_ang_diff(a.hdg, b.hdg)) >= same_way:
            return False
        d_back = min(12.0, a.length, b.length)
        ax, ay, _ = road_point_at_s(a.road, max(0.0, a.length - d_back))
        bx, by, _ = road_point_at_s(b.road, max(0.0, b.length - d_back))
        return math.hypot(ax - bx, ay - by) <= SIDE_JOIN_M + 2.0

    sides: list[dict] = []
    claimed: set[str] = set()
    for a in sorted(approaches_for_junction, key=lambda x: int(x.road_id)):
        if a.road_id in claimed:
            continue
        near = [
            (math.hypot(a.x - s["host"].x, a.y - s["host"].y), i)
            for i, s in enumerate(sides)
            if same_carriageway(a, s["host"])
        ]
        near = [(d, i) for d, i in near if d <= SIDE_JOIN_M]
        if near:
            side = sides[min(near)[1]]
            side["members"].append(a)
            side["host"] = pick_curbside_host(side["members"], side["hdg"])
            claimed.add(a.road_id)
            continue
        members = [
            b
            for b in approaches_for_junction
            if b.road_id not in claimed
            and same_carriageway(a, b)
            and math.hypot(b.x - a.x, b.y - a.y) <= SIDE_RADIUS_M
        ]
        claimed.update(m.road_id for m in members)
        sides.append(
            {
                "host": pick_curbside_host(members, a.hdg),
                "members": members,
                "hdg": a.hdg,
            }
        )
    return sides


def road_speed_info(road: ET.Element) -> tuple[str, int]:
    """Return `(road_type, speed_kmh)` from `<road><type><speed/></type>`."""
    t_elem = road.find("type")
    if t_elem is None:
        return ("town", 30)
    rtype = t_elem.get("type", "town")
    sp_elem = t_elem.find("speed")
    if sp_elem is None:
        return (rtype, 80 if rtype == "motorway" else 30)
    try:
        kmh = int(round(float(sp_elem.get("max", "30"))))
    except ValueError:
        kmh = 30
    return (rtype, kmh)


def clear_curb_pose_at_start(
    road: ET.Element,
    length: float,
    lane_offset: float,
    right_width: float,
    surface_grid: RoadSurfaceGrid | None,
    min_margin: float = 0.8,
    max_extra_m: float = 42.0,
) -> tuple[float, float]:
    """Return `(s_pos, t)` near the start of `road` placing a speed-limit pole off every lane."""
    s_default = min(max(2.0, 0.25 * length), 6.0) if length < 16.0 else 6.0
    t_base = lane_offset - right_width - POLE_CLEAR_M
    if surface_grid is None:
        return (s_default, t_base)

    steps = int(round(max_extra_m / 0.5))
    best_pose = (s_default, t_base)
    rx0, ry0, rhdg0 = road_point_at_s(road, s_default)
    best_clear = surface_grid.min_clearance(
        *odr_lateral_point(rx0, ry0, rhdg0, t_base),
        road_elevation_at_s(road, s_default),
    )
    if best_clear >= min_margin:
        return best_pose

    offsets = [s_default, 9.0, 12.0, 16.0, 3.0]
    for fwd in offsets:
        s_cand = min(max(1.0, fwd), max(1.0, length - 1.5))
        rx, ry, rhdg = road_point_at_s(road, s_cand)
        z = road_elevation_at_s(road, s_cand)
        for k in range(steps + 1):
            cand_t = t_base - 0.5 * k
            clr = surface_grid.min_clearance(
                *odr_lateral_point(rx, ry, rhdg, cand_t), z
            )
            if clr >= min_margin:
                return (s_cand, cand_t)
            if clr > best_clear:
                best_clear = clr
                best_pose = (s_cand, cand_t)

    t_left_base = lane_offset + POLE_CLEAR_M
    for fwd in offsets:
        s_cand = min(max(1.0, fwd), max(1.0, length - 1.5))
        rx, ry, rhdg = road_point_at_s(road, s_cand)
        z = road_elevation_at_s(road, s_cand)
        for k in range(steps + 1):
            cand_t = t_left_base + 0.5 * k
            clr = surface_grid.min_clearance(
                *odr_lateral_point(rx, ry, rhdg, cand_t), z
            )
            if clr >= min_margin:
                return (s_cand, cand_t)
            if clr > best_clear:
                best_clear = clr
                best_pose = (s_cand, cand_t)
    return best_pose


def emit_stop_signs(
    root: ET.Element,
    approaches,
    signalised_junctions,
    surface_grid: RoadSurfaceGrid | None = None,
    emit_yields: bool = True,
    synthetic: dict[str, str] | None = None,
):
    """Emit kerbside priority signs (Stop `206` and Yield `205`) at unsignalised
    junctions, with `<signalReference>` on sibling parallel lanes:

    - Freeway / ramp unsignalised merges (`type="motorway"`): mainline highway
      through-lanes keep free-flow right-of-way (no sign), while merging ramps /
      secondary arms receive a Yield sign (`205`).
    - Acute 2-arm urban merges (`< 65 deg`, e.g. slip lanes): the merging right-
      hand / lower-speed arm receives a Yield sign (`205`), while the through
      corridor flows freely.
    - Multi-arm urban unsignalised intersections receive Stop signs (`206`)."""
    roads_by_id = {r.get("id"): r for r in root.findall("road")}
    synthetic = synthetic or {}
    by_junc: dict[str, list[Approach]] = defaultdict(list)
    for a in approaches:
        if a.junction not in signalised_junctions and synthetic.get(a.junction) != "fk":
            by_junc[a.junction].append(a)

    n_stop = n_stop_ref = n_stop_junc = 0
    n_yield = n_yield_ref = n_yield_junc = 0
    for jid, j_approaches in sorted(by_junc.items(), key=lambda kv: int(kv[0])):
        sides = group_approach_sides(j_approaches)
        if not sides:
            continue

        side_meta = []
        for s in sides:
            infos = [road_speed_info(m.road) for m in s["members"]]
            is_mw = any(rt == "motorway" for rt, _ in infos)
            spd = max(kmh for _, kmh in infos)
            side_meta.append((is_mw, spd))

        any_motorway = any(is_mw for is_mw, _ in side_meta)
        max_spd = max(spd for _, spd in side_meta)

        # Decide per-side action: "stop", "yield", or "free"
        actions = ["stop"] * len(sides)
        if len(sides) == 1:
            # Pure diverge / fork (1 incoming approach splitting into multiple
            # outgoing branches): zero conflicting traffic, never place a sign.
            actions[0] = "free"
        elif emit_yields and any_motorway:
            # Mainline motorway approaches (>= 80 km/h at max_spd) flow freely;
            # ramps and lower-speed / secondary merges get Yield signs.
            free_indices = [
                i
                for i, (is_mw, spd) in enumerate(side_meta)
                if is_mw and spd >= 80 and spd == max_spd
            ]
            if not free_indices:
                # Fastest side first; at equal speed the motorway side (a
                # 50 km/h ramp beside a 50 km/h town road keeps the priority
                # it had at 60 km/h), then the side with more lanes.
                best_i = max(
                    range(len(sides)),
                    key=lambda i: (
                        side_meta[i][1],
                        side_meta[i][0],
                        len(sides[i]["members"]),
                    ),
                )
                free_indices = [best_i]
            elif len(free_indices) == len(sides) and len(sides) >= 2:
                mean_hdg = sides[0]["hdg"]
                sin_h, cos_h = math.sin(mean_hdg), math.cos(mean_hdg)
                rightmost_i = min(
                    range(len(sides)),
                    key=lambda i: (
                        -sides[i]["host"].x * sin_h + sides[i]["host"].y * cos_h
                    ),
                )
                free_indices = [i for i in free_indices if i != rightmost_i]
            for i in range(len(sides)):
                actions[i] = "free" if i in free_indices else "yield"
        elif emit_yields and len(sides) == 2:
            hdg_diff = abs(_ang_diff(sides[0]["hdg"], sides[1]["hdg"]))
            if hdg_diff < math.radians(55):
                # Acute slip-lane / Y-merge: major corridor flows freely, minor/rightmost yields.
                if side_meta[0][1] != side_meta[1][1]:
                    yield_i = 0 if side_meta[0][1] < side_meta[1][1] else 1
                elif len(sides[0]["members"]) != len(sides[1]["members"]):
                    yield_i = (
                        0 if len(sides[0]["members"]) < len(sides[1]["members"]) else 1
                    )
                else:
                    sin_h, cos_h = math.sin(sides[0]["hdg"]), math.cos(sides[0]["hdg"])
                    l0 = -sides[0]["host"].x * sin_h + sides[0]["host"].y * cos_h
                    l1 = -sides[1]["host"].x * sin_h + sides[1]["host"].y * cos_h
                    yield_i = 0 if l0 < l1 else 1
                actions[yield_i] = "yield"
                actions[1 - yield_i] = "free"

        if jid in synthetic:
            # Merge: only the yield rules above apply, never a stop sign.
            actions = ["free" if a == "stop" else a for a in actions]

        j_had_stop = j_had_yield = False
        for side, act in zip(sides, actions):
            if act == "free":
                continue
            host = side["host"]
            is_yield = act == "yield"
            prefix = "yield" if is_yield else "stop"
            stype = YIELD_SIGN_TYPE if is_yield else STOP_SIGN_TYPE
            sname = "YieldSign" if is_yield else "StopSign"
            sid = f"{prefix}{jid}_{host.road_id}"
            s_pos, t = clear_curb_pose(host, surface_grid)
            # Keep stop/yield trigger s within 5 m of the stop line even on flared corners
            # so UStopSignComponent never places its trigger box far upstream of the junction.
            s_stopline = max(0.0, host.length - STOPLINE_SETBACK_M)
            if s_stopline - s_pos > 3.0:
                s_pos = max(0.0, host.length - 5.0)

            signals = host.road.find("signals")
            if signals is None:
                signals = ET.SubElement(host.road, "signals")
            sig = ET.SubElement(
                signals,
                "signal",
                s=f"{s_pos:.6f}",
                t=f"{t:.6f}",
                id=sid,
                name=f"{sname}_{jid}_{host.road_id}",
                dynamic="no",
                orientation="-",
                zOffset=f"{SIGN_MOUNT_HEIGHT_M:.6f}",
                country="OpenDRIVE",
                type=stype,
                subtype="-1",
                value="-1.0",
                unit="",
                height="0.8",
                width="0.8",
                text="",
                hOffset="0.0",
                pitch="0.0",
                roll="0.0",
            )
            ET.SubElement(sig, "validity", fromLane=f"-{host.n_lanes}", toLane="-1")
            if is_yield:
                n_yield += 1
                j_had_yield = True
            else:
                n_stop += 1
                j_had_stop = True

            for m in side["members"]:
                if m.road_id == host.road_id:
                    continue
                mroad = roads_by_id.get(m.road_id)
                if mroad is None:
                    continue
                msig = mroad.find("signals")
                if msig is None:
                    msig = ET.SubElement(mroad, "signals")
                mt = m.lane_offset - m.right_width - POLE_CLEAR_M
                ref = ET.SubElement(
                    msig,
                    "signalReference",
                    s=f"{max(0.0, m.length - STOPLINE_SETBACK_M):.6f}",
                    t=f"{mt:.6f}",
                    id=sid,
                    orientation="-",
                )
                ET.SubElement(ref, "validity", fromLane=f"-{m.n_lanes}", toLane="-1")
                if is_yield:
                    n_yield_ref += 1
                else:
                    n_stop_ref += 1
        if j_had_stop:
            n_stop_junc += 1
        if j_had_yield:
            n_yield_junc += 1
    return n_stop, n_stop_ref, n_stop_junc, n_yield, n_yield_ref, n_yield_junc


VALID_CARLA_SPEEDS_KMH = (30, 40, 50, 60, 70, 80, 90, 100, 110, 120)


def emit_speed_limits(
    root: ET.Element, surface_grid: RoadSurfaceGrid | None = None
) -> tuple[int, int]:
    """Emit kerbside speed-limit signs (`type="274"`, `country="US"`) at road
    entries and speed-zone transitions, with `<signalReference>` on sibling
    parallel lanes so `USpeedLimitComponent` updates `vehicle.get_speed_limit()`
    and Traffic Manager target speeds across every lane."""
    roads_by_id = {r.get("id"): r for r in root.findall("road")}
    # Map (junction_id, successor_ordinary_road_id) -> set of incoming ordinary road speeds
    junc_in_speeds: dict[tuple[str, str], set[int]] = defaultdict(set)
    for j in root.findall("junction"):
        jid = j.get("id")
        for conn in j.findall("connection"):
            inc_r = roads_by_id.get(conn.get("incomingRoad"))
            con_r = roads_by_id.get(conn.get("connectingRoad"))
            if inc_r is None or con_r is None:
                continue
            succ = con_r.find("link/successor")
            if succ is not None and succ.get("elementType") == "road":
                out_rid = succ.get("elementId")
                _, inc_spd = road_speed_info(inc_r)
                junc_in_speeds[(jid, out_rid)].add(inc_spd)

    candidates = []
    has_explicit_type = False
    for road in root.findall("road"):
        if road.get("junction", "-1") != "-1":
            continue
        if road.find("type/speed") is not None:
            has_explicit_type = True
        length = float(road.get("length", 0.0))
        if length < 12.0:
            continue
        s_ref = min(6.0, 0.35 * length)
        lane_offset, n_driving, widths, _ = road_lane_state(road, s_ref)
        if not n_driving:
            continue
        rtype, spd = road_speed_info(road)
        snap_spd = min(VALID_CARLA_SPEEDS_KMH, key=lambda v: abs(v - spd))

        pred = road.find("link/predecessor")
        need_sign = False
        if pred is None:
            need_sign = True
        elif pred.get("elementType") == "road":
            pr = roads_by_id.get(pred.get("elementId"))
            if pr is None or road_speed_info(pr)[1] != spd:
                need_sign = True
        elif pred.get("elementType") == "junction":
            in_spds = junc_in_speeds.get((pred.get("elementId"), road.get("id")), set())
            if not in_spds or any(s != spd for s in in_spds):
                need_sign = True

        if not need_sign:
            continue

        lane_width = widths[0] if widths else 4.0
        right_width = sum(widths) if widths else (n_driving * lane_width)
        x0, y0, hdg0 = road_point_at_s(road, s_ref)
        candidates.append(
            {
                "road": road,
                "road_id": road.get("id"),
                "length": length,
                "n_lanes": n_driving,
                "lane_offset": lane_offset,
                "lane_width": lane_width,
                "right_width": right_width,
                "speed_kmh": snap_spd,
                "road_type": rtype,
                "x": x0,
                "y": y0,
                "hdg": hdg0,
                "s_ref": s_ref,
            }
        )

    if not has_explicit_type:
        return 0, 0

    # Group parallel corridor lanes with the same speed limit and road type at
    # their start (a 50 km/h ramp never shares a pole with a 50 km/h street).
    same_way = math.radians(25)
    groups: list[dict] = []
    claimed: set[str] = set()
    for c in sorted(candidates, key=lambda d: int(d["road_id"])):
        if c["road_id"] in claimed:
            continue
        near = [
            (math.hypot(c["x"] - g["host"]["x"], c["y"] - g["host"]["y"]), i)
            for i, g in enumerate(groups)
            if (g["speed_kmh"], g["road_type"]) == (c["speed_kmh"], c["road_type"])
            and abs(_ang_diff(c["hdg"], g["hdg"])) < same_way
        ]
        near = [(d, i) for d, i in near if d <= SIDE_JOIN_M]
        if near:
            g = groups[min(near)[1]]
            g["members"].append(c)
            claimed.add(c["road_id"])
            continue
        members = [
            b
            for b in candidates
            if b["road_id"] not in claimed
            and (b["speed_kmh"], b["road_type"]) == (c["speed_kmh"], c["road_type"])
            and abs(_ang_diff(b["hdg"], c["hdg"])) < same_way
            and math.hypot(b["x"] - c["x"], b["y"] - c["y"]) <= SIDE_RADIUS_M
        ]
        claimed.update(m["road_id"] for m in members)
        groups.append(
            {
                "members": members,
                "hdg": c["hdg"],
                "speed_kmh": c["speed_kmh"],
                "road_type": c["road_type"],
                "host": members[0],
            }
        )

    # Pick rightmost kerbside host per corridor group, and suppress duplicate
    # physical poles within 25 m along the same direction (while still giving
    # inner/nearby lanes a <signalReference> trigger box!).
    placed_poles: list[tuple[int, str, float, float, float, str]] = []
    n_sig = n_ref = 0
    for g in groups:
        sin_h, cos_h = math.sin(g["hdg"]), math.cos(g["hdg"])
        host = min(
            g["members"],
            key=lambda m: (
                -m["x"] * sin_h + m["y"] * cos_h + (m["lane_offset"] - m["right_width"])
            ),
        )
        g["host"] = host
        kmh = g["speed_kmh"]

        reuse_sid = None
        for p_kmh, p_type, px, py, phdg, psid in placed_poles:
            if (
                (p_kmh, p_type) == (kmh, g["road_type"])
                and abs(_ang_diff(host["hdg"], phdg)) < same_way
                and math.hypot(host["x"] - px, host["y"] - py) <= 22.0
            ):
                reuse_sid = psid
                break

        if reuse_sid is None:
            sid = f"spd{host['road_id']}_{kmh}"
            s_pos, t = clear_curb_pose_at_start(
                host["road"],
                host["length"],
                host["lane_offset"],
                host["right_width"],
                surface_grid,
            )
            signals = host["road"].find("signals")
            if signals is None:
                signals = ET.SubElement(host["road"], "signals")
            sig = ET.SubElement(
                signals,
                "signal",
                s=f"{s_pos:.6f}",
                t=f"{t:.6f}",
                id=sid,
                name=f"SpeedLimit_{kmh}_{host['road_id']}",
                dynamic="no",
                orientation="-",
                zOffset=f"{SIGN_MOUNT_HEIGHT_M:.6f}",
                country="US",
                type=SPEED_LIMIT_TYPE,
                subtype=str(kmh),
                value=f"{float(kmh):.1f}",
                unit="km/h",
                height="0.75",
                width="0.6",
                text=str(kmh),
                hOffset="0.0",
                pitch="0.0",
                roll="0.0",
            )
            ET.SubElement(sig, "validity", fromLane=f"-{host['n_lanes']}", toLane="-1")
            placed_poles.append(
                (kmh, g["road_type"], host["x"], host["y"], host["hdg"], sid)
            )
            n_sig += 1
            target_sid = sid
            ref_members = [m for m in g["members"] if m["road_id"] != host["road_id"]]
        else:
            target_sid = reuse_sid
            ref_members = list(g["members"])

        for m in ref_members:
            msig = m["road"].find("signals")
            if msig is None:
                msig = ET.SubElement(m["road"], "signals")
            mt = m["lane_offset"] - m["right_width"] - POLE_CLEAR_M
            ref = ET.SubElement(
                msig,
                "signalReference",
                s=f"{m['s_ref']:.6f}",
                t=f"{mt:.6f}",
                id=target_sid,
                orientation="-",
            )
            ET.SubElement(ref, "validity", fromLane=f"-{m['n_lanes']}", toLane="-1")
            n_ref += 1

    return n_sig, n_ref


def emit(
    root: ET.Element,
    by_junction,
    verbose=False,
    surface_grid: RoadSurfaceGrid | None = None,
):
    roads_by_id = {r.get("id"): r for r in root.findall("road")}
    junctions_by_id = {j.get("id"): j for j in root.findall("junction")}

    n_sig = n_ref = n_ctl = 0
    for jid, sides in sorted(by_junction.items(), key=lambda kv: int(kv[0])):
        phases = phase_of(sides)
        per_phase = defaultdict(list)

        for si, side in enumerate(sides):
            host = pick_curbside_host(side["members"], side["hdg"])
            side["host"] = host
            sid = f"s{jid}_{si}"
            n_side = host.n_lanes
            # Pole outboard of the rightmost lane, pushed clear of any slip lane
            # or opposing carriageway in the map.
            s_pos, t = clear_curb_pose(host, surface_grid)

            signals = host.road.find("signals")
            if signals is None:
                signals = ET.SubElement(host.road, "signals")
            sig = ET.SubElement(
                signals,
                "signal",
                s=f"{s_pos:.6f}",
                t=f"{t:.6f}",
                id=sid,
                name=f"TrafficLight_{jid}_{si}",
                dynamic="yes",
                orientation="-",
                zOffset=f"{MOUNT_HEIGHT_M:.6f}",
                country="OpenDRIVE",
                type=SIGNAL_TYPE,
                subtype="-1",
                value="-1.0",
                unit="",
                height="1.2",
                width="0.4",
                text="",
                hOffset="0.0",
                pitch="0.0",
                roll="0.0",
            )
            # NEVER 0/0 - that is silently deleted. NEVER omitted either: the
            # default generator only runs for an empty set and the trigger box
            # would then be built from nothing.
            ET.SubElement(sig, "validity", fromLane=f"-{n_side}", toLane="-1")
            n_sig += 1
            per_phase[phases[si]].append(sid)

            # Every other lane of the same approach needs its own reference, or
            # InitializeSign builds no trigger box for it and TrafficLightStage
            # routes those vehicles through as if the junction were unsignalised.
            for m in side["members"]:
                if m.road_id == host.road_id:
                    continue
                mroad = roads_by_id.get(m.road_id)
                if mroad is None:
                    continue
                msig = mroad.find("signals")
                if msig is None:
                    msig = ET.SubElement(mroad, "signals")
                mt = m.lane_offset - m.right_width - POLE_CLEAR_M
                ref = ET.SubElement(
                    msig,
                    "signalReference",
                    s=f"{max(0.0, m.length - STOPLINE_SETBACK_M):.6f}",
                    t=f"{mt:.6f}",
                    id=sid,
                    orientation="-",
                )
                ET.SubElement(ref, "validity", fromLane=f"-{m.n_lanes}", toLane="-1")
                n_ref += 1

        junction = junctions_by_id.get(jid)
        for ph, sids in sorted(per_phase.items()):
            cid = f"ct{jid}_{ph}"
            ctl = ET.SubElement(
                root,
                "controller",
                id=cid,
                name=f"Controller_{jid}_{ph}",
                sequence=str(ph),
            )
            for sid in sids:
                ET.SubElement(ctl, "control", signalId=sid, type="0")
            n_ctl += 1
            # JunctionParser -> AddJunctionController. Without this the
            # controller has no junction and SpawnTrafficLights logs an error.
            if junction is not None:
                ET.SubElement(junction, "controller", id=cid, type="0")

    return n_sig, n_ref, n_ctl


def indent(elem, level=0):
    pad = "\n" + "    " * level
    if len(elem):
        if not (elem.text or "").strip():
            elem.text = pad + "    "
        for child in elem:
            indent(child, level + 1)
        if not (elem.tail or "").strip():
            elem.tail = pad
        if not (child.tail or "").strip():
            child.tail = pad
    elif level and not (elem.tail or "").strip():
        elem.tail = pad


def read_root(path):
    with open(path, "rb") as fh:
        raw = fh.read()
    for enc in ("utf-8-sig", "utf-8", "utf-16", "utf-16-le"):
        try:
            return ET.fromstring(raw.decode(enc))
        except (UnicodeDecodeError, ET.ParseError):
            continue
    raise ValueError(f"cannot parse {path}")


def selftest() -> int:
    """A two-arm crossroads, built by hand, run end to end."""
    fails = []
    xodr = """<OpenDRIVE>
      <header revMajor="1" revMinor="4" name="t"/>
      <road name="north" length="50.0" id="1" junction="-1">
        <link><successor elementType="junction" elementId="9"/></link>
        <planView><geometry s="0.0" x="0.0" y="-50.0" hdg="1.5707963" length="50.0">
          <paramPoly3 aU="0.0" bU="50.0" cU="0.0" dU="0.0" aV="0.0" bV="0.0" cV="0.0" dV="0.0" pRange="normalized"/>
        </geometry></planView>
        <lanes><laneOffset s="0.0" a="2.0" b="0.0" c="0.0" d="0.0"/>
          <laneSection s="0.0"><right><lane id="-1" type="driving" level="false">
          <width sOffset="0.0" a="4.0" b="0.0" c="0.0" d="0.0"/></lane></right></laneSection>
        </lanes>
      </road>
      <road name="east" length="50.0" id="2" junction="-1">
        <link><successor elementType="junction" elementId="9"/></link>
        <planView><geometry s="0.0" x="-50.0" y="0.0" hdg="0.0" length="50.0">
          <paramPoly3 aU="0.0" bU="50.0" cU="0.0" dU="0.0" aV="0.0" bV="0.0" cV="0.0" dV="0.0" pRange="normalized"/>
        </geometry></planView>
        <lanes><laneOffset s="0.0" a="2.0" b="0.0" c="0.0" d="0.0"/>
          <laneSection s="0.0"><right><lane id="-1" type="driving" level="false">
          <width sOffset="0.0" a="4.0" b="0.0" c="0.0" d="0.0"/></lane></right></laneSection>
        </lanes>
      </road>
      <junction id="9" name="j9"/>
    </OpenDRIVE>"""
    root = ET.fromstring(xodr)
    aps = collect_approaches(root)
    if len(aps) != 2:
        fails.append(f"expected 2 approaches, got {len(aps)}")

    # Both roads end at the origin; lights sit on those side midpoints in UE cm.
    lights = [
        {
            "controlled_side_midpoint": list(odr_to_ue(0.0, 0.0)) + [0.0],
            "type_index": 1,
            "position": [0, 0, 0],
            "z_rotation": 0.0,
        },
    ]
    by_j, matched = build_sides(aps, lights)
    if matched != 1:
        fails.append(f"expected 1 matched light, got {matched}")

    n_sig, n_ref, n_ctl = emit(root, by_j)
    if n_sig != 1:
        fails.append(f"expected 1 signal, got {n_sig}")
    if n_ctl != 1:
        fails.append(f"expected 1 controller, got {n_ctl}")

    sig = root.find(".//signal")
    if sig is None:
        fails.append("no <signal> emitted")
    else:
        if sig.get("type") != SIGNAL_TYPE:
            fails.append(f"type is {sig.get('type')}, not {SIGNAL_TYPE}")
        if sig.get("orientation") != "-":
            fails.append(f"orientation is {sig.get('orientation')!r}, not '-'")
        v = sig.find("validity")
        if v is None:
            fails.append("signal has no <validity> - CARLA would build no trigger box")
        elif (v.get("fromLane"), v.get("toLane")) == ("0", "0"):
            fails.append(
                "validity is 0/0 - RemoveZeroLaneValiditySignalReferences deletes it"
            )
        elif v.get("toLane") != "-1":
            fails.append(f"validity toLane is {v.get('toLane')}, expected -1")
        # t must clear the carriageway: 2.0 - 1*4.0 - 1.8 = -3.8
        if abs(float(sig.get("t")) + 3.8) > 1e-6:
            fails.append(f"t is {sig.get('t')}, expected -3.8")
        if abs(float(sig.get("s")) - 48.0) > 1e-6:
            fails.append(f"s is {sig.get('s')}, expected 48.0")

    if root.find("junction/controller") is None:
        fails.append(
            "junction has no <controller> reference - controller would have no junction"
        )

    def approach(rid, x_end, y_end, hdg, length=50.0):
        """A one-lane road ENDING at (x_end, y_end) on junction 9."""
        x0, y0 = x_end - length * math.cos(hdg), y_end - length * math.sin(hdg)
        return f"""<road name="r{rid}" length="{length}" id="{rid}" junction="-1">
          <link><successor elementType="junction" elementId="9"/></link>
          <planView><geometry s="0.0" x="{x0}" y="{y0}" hdg="{hdg}" length="{length}">
            <paramPoly3 aU="0.0" bU="{length}" cU="0.0" dU="0.0" aV="0.0" bV="0.0" cV="0.0" dV="0.0" pRange="normalized"/>
          </geometry></planView>
          <lanes><laneOffset s="0.0" a="2.0" b="0.0" c="0.0" d="0.0"/>
            <laneSection s="0.0"><right><lane id="-1" type="driving" level="false">
            <width sOffset="0.0" a="4.0" b="0.0" c="0.0" d="0.0"/></lane></right></laneSection>
          </lanes>
        </road>"""

    def light_at(x, y):
        return {
            "controlled_side_midpoint": list(odr_to_ue(x, y)) + [0.0],
            "type_index": 0,
            "position": [0, 0, 0],
            "z_rotation": 0.0,
        }

    def run(roads_xml, lights_, complete=True, stops=False):
        r = ET.fromstring(
            f'<OpenDRIVE>{roads_xml}<junction id="9" name="j9"/></OpenDRIVE>'
        )
        grid = RoadSurfaceGrid(r)
        aps_ = collect_approaches(r)
        bj, _ = build_sides(aps_, lights_)
        if complete:
            complete_sides(aps_, bj)
        emit(r, bj, surface_grid=grid)
        if stops:
            emit_stop_signs(r, aps_, set(bj), surface_grid=grid)
        return r, bj, grid

    def governed(r):
        return {
            road.get("id")
            for road in r.findall("road")
            if road.find("signals/signal") is not None
            or road.find("signals/signalReference") is not None
        }

    # Perpendicular arms, one light each: two sides, and they must not share a
    # phase - opposing traffic would get green together.
    r2, bj2, _ = run(
        approach(1, 2.0, -8.0, math.pi / 2) + approach(2, -8.0, -2.0, 0.0),
        [light_at(2.0, -8.0), light_at(-8.0, -2.0)],
    )
    ph = phase_of(bj2.get("9", []))
    if len(bj2.get("9", [])) != 2 or len(set(ph.values())) != 2:
        fails.append(
            f"perpendicular arms should be two sides in two phases, "
            f"got {len(bj2.get('9', []))} side(s), phases {ph}"
        )
    if len(r2.findall("controller")) != 2:
        fails.append(f"expected 2 controllers, got {len(r2.findall('controller'))}")

    # Skewed 3-arm junction (like Small City 10057: opposing corridor at 59 deg /
    # -121 deg plus a skewed T-stem at 98.6 deg, 39.6 deg off the corridor):
    # the T-stem must receive its own phase rather than merging all 3 arms into
    # one single-controller permanent-green phase.
    ph_skew = phase_of(
        [
            {"hdg": math.radians(59.0)},
            {"hdg": math.radians(98.6)},
            {"hdg": math.radians(-121.0)},
        ]
    )
    if (
        len(set(ph_skew.values())) != 2
        or ph_skew[0] != ph_skew[2]
        or ph_skew[1] == ph_skew[0]
    ):
        fails.append(
            f"skewed 3-arm T-junction should split into 2 phases with opposing arms paired, got {ph_skew}"
        )

    # Three parallel lanes of one approach, with lights near either end of it.
    # The middle lane is within reach of both; it must answer to ONE of them.
    r3, _, _ = run(
        "".join(approach(i, 3.5 * i, 0.0, math.pi / 2) for i in (1, 2, 3)),
        [light_at(1.5, 0.0), light_at(13.0, 0.0)],
    )
    for road in r3.findall("road"):
        n = len(road.findall("signals/signal")) + len(
            road.findall("signals/signalReference")
        )
        if n > 1:
            fails.append(f"road {road.get('id')} is governed by {n} signals")

    # A signalised junction where Epic authored a light for only ONE of its two
    # arms. The other arm used to get nothing - no light and no stop sign - and
    # its traffic crossed whatever the light showed.
    arms = approach(1, 2.0, -8.0, math.pi / 2) + approach(2, -8.0, -2.0, 0.0)
    r4, bj4, _ = run(arms, [light_at(2.0, -8.0)])
    if governed(r4) != {"1", "2"}:
        fails.append(
            f"only roads {sorted(governed(r4))} are governed; every "
            "approach to a signalised junction needs a light"
        )
    elif len(set(phase_of(bj4["9"]).values())) != 2:
        fails.append("the arm given a light must run in its own phase")
    r4_old, _, _ = run(arms, [light_at(2.0, -8.0)], complete=False)
    if governed(r4_old) != {"1"}:
        fails.append("fixture no longer reproduces the uncontrolled arm")

    # A three-lane approach whose outer lane ends beyond SIDE_RADIUS_M of the
    # light: it belongs to the same light, as a reference - not a second light.
    # AND the <signal> pole must sit on the RIGHTMOST lane (road 3 at x=10.5),
    # clear of all driving lanes - never in the middle of road 2!
    r5, _, g5 = run(
        "".join(approach(i, 3.5 * i, 0.0, math.pi / 2) for i in (1, 2, 3)),
        [light_at(1.0, 0.0)],
    )
    n_sig = len(r5.findall("road/signals/signal"))
    n_ref = len(r5.findall("road/signals/signalReference"))
    if (n_sig, n_ref, len(governed(r5))) != (1, 2, 3):
        fails.append(
            f"wide approach: {n_sig} signals, {n_ref} references, "
            f"{len(governed(r5))} lanes governed - expected 1, 2, 3"
        )
    sig_roads = [
        rd.get("id")
        for rd in r5.findall("road")
        if rd.find("signals/signal") is not None
    ]
    if sig_roads != ["3"]:
        fails.append(
            f"multi-lane traffic light pole should sit on rightmost road 3, got {sig_roads}"
        )
    for rd in r5.findall("road"):
        for sg in rd.findall("signals/signal"):
            rx, ry, rhdg = road_point_at_s(rd, float(sg.get("s")))
            px, py = odr_lateral_point(rx, ry, rhdg, float(sg.get("t")))
            if g5.min_clearance(px, py) < 0.5:
                fails.append(
                    f"signal {sg.get('id')} overlaps a driving lane (clearance {g5.min_clearance(px, py):.2f} m)"
                )

    # Unsignalised 3-lane approach at a 2-arm intersection: ONE kerbside stop sign
    # on rightmost road 3 + 2 <signalReference>s on inner roads 1 & 2, clear of
    # every driving lane (a 1-arm diverge fork gets no sign!).
    r6, _, g6 = run(
        "".join(approach(i, 3.5 * i, 0.0, math.pi / 2) for i in (1, 2, 3))
        + approach(4, -8.0, 2.0, 0.0),
        [],
        stops=True,
    )
    stop_sigs = [
        rd.get("id")
        for rd in r6.findall("road")
        if rd.find("signals/signal") is not None
    ]
    stop_refs = len(r6.findall("road/signals/signalReference"))
    if stop_sigs != ["3", "4"] or stop_refs != 2 or len(governed(r6)) != 4:
        fails.append(
            f"multi-lane stop sign: expected poles on ['3', '4'] + 2 refs, got {stop_sigs} + {stop_refs} refs"
        )
    for rd in r6.findall("road"):
        for sg in rd.findall("signals/signal"):
            rx, ry, rhdg = road_point_at_s(rd, float(sg.get("s")))
            px, py = odr_lateral_point(rx, ry, rhdg, float(sg.get("t")))
            if g6.min_clearance(px, py) < 0.5:
                fails.append(f"stop sign {sg.get('id')} overlaps a driving lane")

    # Freeway unsignalised merge: mainline (>= 80 km/h) flows freely without any
    # sign, while the 50 km/h on-ramp receives a Yield sign (`205`).
    fwy_xml = """
      <road name="main" length="50.0" id="1" junction="-1">
        <link><successor elementType="junction" elementId="9"/></link>
        <type s="0.0" type="motorway"><speed max="90" unit="km/h"/></type>
        <planView><geometry s="0.0" x="-50.0" y="0.0" hdg="0.0" length="50.0">
          <paramPoly3 aU="0.0" bU="50.0" cU="0.0" dU="0.0" aV="0.0" bV="0.0" cV="0.0" dV="0.0" pRange="normalized"/>
        </geometry></planView>
        <lanes><laneOffset s="0.0" a="2.0" b="0.0" c="0.0" d="0.0"/>
          <laneSection s="0.0"><right><lane id="-1" type="driving" level="false">
          <width sOffset="0.0" a="4.0" b="0.0" c="0.0" d="0.0"/></lane></right></laneSection>
        </lanes>
      </road>
      <road name="ramp" length="50.0" id="2" junction="-1">
        <link><successor elementType="junction" elementId="9"/></link>
        <type s="0.0" type="motorway"><speed max="50" unit="km/h"/></type>
        <planView><geometry s="0.0" x="-48.0" y="-15.0" hdg="0.30" length="50.0">
          <paramPoly3 aU="0.0" bU="50.0" cU="0.0" dU="0.0" aV="0.0" bV="0.0" cV="0.0" dV="0.0" pRange="normalized"/>
        </geometry></planView>
        <lanes><laneOffset s="0.0" a="2.0" b="0.0" c="0.0" d="0.0"/>
          <laneSection s="0.0"><right><lane id="-1" type="driving" level="false">
          <width sOffset="0.0" a="4.0" b="0.0" c="0.0" d="0.0"/></lane></right></laneSection>
        </lanes>
      </road>
      <road name="out" length="50.0" id="3" junction="-1">
        <link><predecessor elementType="junction" elementId="9"/></link>
        <type s="0.0" type="motorway"><speed max="90" unit="km/h"/></type>
        <planView><geometry s="0.0" x="10.0" y="0.0" hdg="0.0" length="50.0">
          <paramPoly3 aU="0.0" bU="50.0" cU="0.0" dU="0.0" aV="0.0" bV="0.0" cV="0.0" dV="0.0" pRange="normalized"/>
        </geometry></planView>
        <lanes><laneOffset s="0.0" a="2.0" b="0.0" c="0.0" d="0.0"/>
          <laneSection s="0.0"><right><lane id="-1" type="driving" level="false">
          <width sOffset="0.0" a="4.0" b="0.0" c="0.0" d="0.0"/></lane></right></laneSection>
        </lanes>
      </road>"""
    r7 = ET.fromstring(f'<OpenDRIVE>{fwy_xml}<junction id="9" name="j9"/></OpenDRIVE>')
    g7 = RoadSurfaceGrid(r7)
    aps7 = collect_approaches(r7)
    emit_stop_signs(r7, aps7, set(), surface_grid=g7)
    emit_speed_limits(r7, surface_grid=g7)
    r1_types = [
        sg.get("type") for sg in r7.find("road[@id='1']").findall("signals/signal")
    ]
    r2_types = [
        sg.get("type") for sg in r7.find("road[@id='2']").findall("signals/signal")
    ]
    r3_types = [
        sg.get("type") for sg in r7.find("road[@id='3']").findall("signals/signal")
    ]
    if STOP_SIGN_TYPE in r1_types or YIELD_SIGN_TYPE in r1_types:
        fails.append(
            f"mainline freeway road 1 must not get a stop/yield sign, got {r1_types}"
        )
    if YIELD_SIGN_TYPE not in r2_types:
        fails.append(
            f"on-ramp road 2 should get a Yield sign ({YIELD_SIGN_TYPE}), got {r2_types}"
        )
    if SPEED_LIMIT_TYPE not in r3_types:
        fails.append(
            f"outgoing motorway road 3 should get a SpeedLimit sign ({SPEED_LIMIT_TYPE}), got {r3_types}"
        )

    # Urban 3-arm unsignalised T-junction (50 km/h arterial + 30 km/h side street):
    # all urban arms below motorway speed (< 80 km/h) receive STOP signs (206).
    urb_xml = f"""
      <road name="art1" length="50.0" id="1" junction="-1">
        <link><successor elementType="junction" elementId="9"/></link>
        <type s="0.0" type="town"><speed max="50" unit="km/h"/></type>
        <planView><geometry s="0.0" x="-50.0" y="0.0" hdg="0.0" length="50.0">
          <paramPoly3 aU="0.0" bU="50.0" cU="0.0" dU="0.0" aV="0.0" bV="0.0" cV="0.0" dV="0.0" pRange="normalized"/>
        </geometry></planView>
        <lanes><laneOffset s="0.0" a="2.0" b="0.0" c="0.0" d="0.0"/>
          <laneSection s="0.0"><right><lane id="-1" type="driving" level="false">
          <width sOffset="0.0" a="4.0" b="0.0" c="0.0" d="0.0"/></lane></right></laneSection>
        </lanes>
      </road>
      <road name="art2" length="50.0" id="2" junction="-1">
        <link><successor elementType="junction" elementId="9"/></link>
        <type s="0.0" type="town"><speed max="50" unit="km/h"/></type>
        <planView><geometry s="0.0" x="50.0" y="4.0" hdg="{math.pi}" length="50.0">
          <paramPoly3 aU="0.0" bU="50.0" cU="0.0" dU="0.0" aV="0.0" bV="0.0" cV="0.0" dV="0.0" pRange="normalized"/>
        </geometry></planView>
        <lanes><laneOffset s="0.0" a="2.0" b="0.0" c="0.0" d="0.0"/>
          <laneSection s="0.0"><right><lane id="-1" type="driving" level="false">
          <width sOffset="0.0" a="4.0" b="0.0" c="0.0" d="0.0"/></lane></right></laneSection>
        </lanes>
      </road>
      <road name="stem" length="50.0" id="3" junction="-1">
        <link><successor elementType="junction" elementId="9"/></link>
        <type s="0.0" type="town"><speed max="30" unit="km/h"/></type>
        <planView><geometry s="0.0" x="0.0" y="-50.0" hdg="{math.pi / 2}" length="50.0">
          <paramPoly3 aU="0.0" bU="50.0" cU="0.0" dU="0.0" aV="0.0" bV="0.0" cV="0.0" dV="0.0" pRange="normalized"/>
        </geometry></planView>
        <lanes><laneOffset s="0.0" a="2.0" b="0.0" c="0.0" d="0.0"/>
          <laneSection s="0.0"><right><lane id="-1" type="driving" level="false">
          <width sOffset="0.0" a="4.0" b="0.0" c="0.0" d="0.0"/></lane></right></laneSection>
        </lanes>
      </road>"""
    r8 = ET.fromstring(f'<OpenDRIVE>{urb_xml}<junction id="9" name="j9"/></OpenDRIVE>')
    emit_stop_signs(r8, collect_approaches(r8), set(), surface_grid=RoadSurfaceGrid(r8))
    urb_stops = [sg.get("type") for sg in r8.findall("road/signals/signal")]
    if urb_stops != [STOP_SIGN_TYPE, STOP_SIGN_TYPE, STOP_SIGN_TYPE]:
        fails.append(
            f"urban 3-arm T-junction should emit 3 STOP signs ({STOP_SIGN_TYPE}), got {urb_stops}"
        )

    # Synthetic junctions from zonegraph_to_roadnetwork.py. A fork (_fk) gets no
    # sign. A merge (_mg) gets the yield rules but never a stop sign: the
    # freeway ramp still yields, the urban T-junction stays free.
    def sign_types(xml: str, name: str) -> list[str]:
        r = ET.fromstring(
            f'<OpenDRIVE>{xml}<junction id="9" name="{name}"/></OpenDRIVE>'
        )
        syn = synthetic_junctions(r)
        emit_stop_signs(
            r,
            collect_approaches(r),
            set(),
            surface_grid=RoadSurfaceGrid(r),
            synthetic=syn,
        )
        return [
            sg.get("type")
            for sg in r.findall("road/signals/signal")
            if sg.get("type") in (STOP_SIGN_TYPE, YIELD_SIGN_TYPE)
        ]

    if synthetic_junctions(
        ET.fromstring(
            '<OpenDRIVE><junction id="9" name="zg_fk0"/><junction id="10" name="zg_mg3"/>'
            '<junction id="11" name="zg_j7"/></OpenDRIVE>'
        )
    ) != {"9": "fk", "10": "mg"}:
        fails.append("synthetic_junctions must recognise _fk<N> and _mg<N> names only")
    if sign_types(urb_xml, "zg_fk0") or sign_types(urb_xml, "zg_mg0"):
        fails.append("fork and merge junctions must not get a stop sign")
    if sign_types(fwy_xml, "zg_fk0"):
        fails.append("a fork junction must not get any sign")
    if sign_types(fwy_xml, "zg_mg0") != [YIELD_SIGN_TYPE]:
        fails.append(
            "the freeway ramp must still yield at a merge junction, got "
            f"{sign_types(fwy_xml, 'zg_mg0')}"
        )

    # A road with a lane that opens over its second half (laneSections at s = 0
    # and 50, the second lane's width a cubic 0 -> 4 m). Its approach end has
    # TWO lanes, 8 m of carriageway, and the surface grid must cover the opened
    # lane at the end but not at the start.
    c, d = 3 * 4.0 / 50.0**2, -2 * 4.0 / 50.0**3
    pk_xml = f"""<OpenDRIVE>
      <road name="pocket" length="100.0" id="1" junction="-1">
        <link><successor elementType="junction" elementId="9"/></link>
        <planView><geometry s="0.0" x="0.0" y="0.0" hdg="0.0" length="100.0">
          <paramPoly3 aU="0.0" bU="100.0" cU="0.0" dU="0.0" aV="0.0" bV="0.0" cV="0.0" dV="0.0" pRange="normalized"/>
        </geometry></planView>
        <lanes><laneOffset s="0.0" a="2.0" b="0.0" c="0.0" d="0.0"/>
          <laneSection s="0.0"><right><lane id="-1" type="driving" level="false">
            <width sOffset="0.0" a="4.0" b="0.0" c="0.0" d="0.0"/></lane></right></laneSection>
          <laneSection s="50.0"><right>
            <lane id="-1" type="driving" level="false">
              <width sOffset="0.0" a="4.0" b="0.0" c="0.0" d="0.0"/></lane>
            <lane id="-2" type="driving" level="false">
              <width sOffset="0.0" a="0.0" b="0.0" c="{c}" d="{d}"/></lane>
          </right></laneSection>
        </lanes>
      </road>
      <junction id="9" name="j9"/>
    </OpenDRIVE>"""
    rp = ET.fromstring(pk_xml)
    aps_p = collect_approaches(rp)
    if (
        len(aps_p) != 1
        or aps_p[0].n_lanes != 2
        or abs(aps_p[0].right_width - 8.0) > 1e-6
    ):
        fails.append(
            "pocket road approach should have 2 lanes and 8 m of carriageway at its end, "
            f"got {[(a.n_lanes, a.right_width) for a in aps_p]}"
        )
    grid_p = RoadSurfaceGrid(rp)
    if grid_p.min_clearance(95.0, -4.0) >= 0.0:
        fails.append(
            "surface grid must cover the lane that has opened by s=95 (t=-4 m)"
        )
    if grid_p.min_clearance(10.0, -4.0) <= 0.0:
        fails.append(
            "surface grid must not cover t=-4 m at s=10, before the lane opens"
        )

    # The same lane opening over the whole road in ONE laneSection (a pocket
    # whose taper spans its road): only the width cubic says the lane is there.
    c1, d1 = 3 * 4.0 / 100.0**2, -2 * 4.0 / 100.0**3
    grid_1 = RoadSurfaceGrid(
        ET.fromstring(f"""<OpenDRIVE>
      <road name="pocket1" length="100.0" id="1" junction="-1">
        <planView><geometry s="0.0" x="0.0" y="0.0" hdg="0.0" length="100.0">
          <paramPoly3 aU="0.0" bU="100.0" cU="0.0" dU="0.0" aV="0.0" bV="0.0" cV="0.0" dV="0.0" pRange="normalized"/>
        </geometry></planView>
        <lanes><laneOffset s="0.0" a="2.0" b="0.0" c="0.0" d="0.0"/>
          <laneSection s="0.0"><right>
            <lane id="-1" type="driving" level="false">
              <width sOffset="0.0" a="4.0" b="0.0" c="0.0" d="0.0"/></lane>
            <lane id="-2" type="driving" level="false">
              <width sOffset="0.0" a="0.0" b="0.0" c="{c1}" d="{d1}"/></lane>
          </right></laneSection>
        </lanes>
      </road></OpenDRIVE>""")
    )
    if grid_1.min_clearance(95.0, -4.0) >= 0.0:
        fails.append(
            "single-section pocket road: the grid must cover t=-4 m at s=95, where "
            "lane -2 is 3.97 m wide"
        )
    if grid_1.min_clearance(10.0, -4.0) <= 0.0:
        fails.append(
            "single-section pocket road: the grid must not cover t=-4 m at s=10"
        )

    # A viaduct 8 m up: a pole on the ground under it is clear of the viaduct's
    # lane, a pole at the viaduct's height or without a height is not.
    grid_v = RoadSurfaceGrid(
        ET.fromstring("""<OpenDRIVE>
      <road name="viaduct" length="100.0" id="1" junction="-1">
        <planView><geometry s="0.0" x="0.0" y="0.0" hdg="0.0" length="100.0">
          <paramPoly3 aU="0.0" bU="100.0" cU="0.0" dU="0.0" aV="0.0" bV="0.0" cV="0.0" dV="0.0" pRange="normalized"/>
        </geometry></planView>
        <elevationProfile><elevation s="0.0" a="8.0" b="0.0" c="0.0" d="0.0"/></elevationProfile>
        <lanes><laneSection s="0.0"><right>
            <lane id="-1" type="driving" level="false">
              <width sOffset="0.0" a="4.0" b="0.0" c="0.0" d="0.0"/></lane>
          </right></laneSection>
        </lanes>
      </road></OpenDRIVE>""")
    )
    if grid_v.min_clearance(50.0, -2.0, 0.0) <= 0.0:
        fails.append(
            "a pole on the ground 8 m under a viaduct must be clear of the viaduct's lane"
        )
    if (
        grid_v.min_clearance(50.0, -2.0, 8.0) >= 0.0
        or grid_v.min_clearance(50.0, -2.0) >= 0.0
    ):
        fails.append(
            "a pole at the viaduct's height, or without a height, must be inside its lane"
        )

    # A 50 km/h ramp next to a 50 km/h town road. They share neither a
    # speed-limit pole nor a yield decision by speed alone: the ramp keeps
    # priority over the town road as it did at 60 km/h.
    def two_roads(junction: bool) -> ET.Element:
        link = (
            '<link><successor elementType="junction" elementId="9"/></link>'
            if junction
            else ""
        )
        xml = ""
        for rid, rtype, x0, y0, hdg in (
            ("1", "town", -50.0, 0.0, 0.0),
            (
                "2",
                "motorway",
                -48.0,
                -15.0 if junction else -5.0,
                0.30 if junction else 0.0,
            ),
        ):
            xml += f"""
      <road name="r{rid}" length="50.0" id="{rid}" junction="-1">{link}
        <type s="0.0" type="{rtype}"><speed max="50" unit="km/h"/></type>
        <planView><geometry s="0.0" x="{x0}" y="{y0}" hdg="{hdg}" length="50.0">
          <paramPoly3 aU="0.0" bU="50.0" cU="0.0" dU="0.0" aV="0.0" bV="0.0" cV="0.0" dV="0.0" pRange="normalized"/>
        </geometry></planView>
        <lanes><laneOffset s="0.0" a="2.0" b="0.0" c="0.0" d="0.0"/>
          <laneSection s="0.0"><right><lane id="-1" type="driving" level="false">
          <width sOffset="0.0" a="4.0" b="0.0" c="0.0" d="0.0"/></lane></right></laneSection>
        </lanes>
      </road>"""
        return ET.fromstring(
            f'<OpenDRIVE>{xml}<junction id="9" name="j9"/></OpenDRIVE>'
        )

    rs = two_roads(False)
    emit_speed_limits(rs, surface_grid=RoadSurfaceGrid(rs))
    n_spd = len(rs.findall(f"road/signals/signal[@type='{SPEED_LIMIT_TYPE}']"))
    if n_spd != 2:
        fails.append(
            f"a ramp and a town road at the same speed need a sign each, got {n_spd}"
        )
    ry = two_roads(True)
    emit_stop_signs(ry, collect_approaches(ry), set(), surface_grid=RoadSurfaceGrid(ry))
    ylds = [
        rd.get("id")
        for rd in ry.findall("road")
        if rd.find(f"signals/signal[@type='{YIELD_SIGN_TYPE}']") is not None
    ]
    if ylds != ["1"]:
        fails.append(
            f"ramp vs town road at 50 km/h: the town road (1) must yield, got {ylds}"
        )

    if fails:
        print("SELFTEST FAILED")
        for f in fails:
            print("  -", f)
        return 1
    print(
        "selftest passed - crossroads signal, validity -1..-1, controller "
        "bound to its junction, yield & speed-limit signs, pocket road lanes verified"
    )
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[1])
    ap.add_argument("xodr", nargs="?")
    ap.add_argument("lights", nargs="?")
    ap.add_argument("-o", "--output", default=None)
    ap.add_argument(
        "--no-stop-signs",
        action="store_true",
        help="do not emit stop/yield signs at unsignalised junctions",
    )
    ap.add_argument(
        "--no-speed-limits",
        action="store_true",
        help="do not emit speed-limit signs at road-class transitions",
    )
    ap.add_argument(
        "--no-complete-junctions",
        action="store_true",
        help="leave approaches to a signalised junction that no "
        "authored light binds to WITHOUT any control, as "
        "before. By default they join a side or get a light "
        "of their own - see complete_sides",
    )
    ap.add_argument("--selftest", action="store_true")
    args = ap.parse_args()

    if args.selftest:
        return selftest()
    if not args.xodr or not args.lights:
        ap.error("need an .xodr and a lights .json (or --selftest)")

    root = read_root(args.xodr)
    with open(args.lights, encoding="utf-8") as fh:
        lights = json.load(fh)["lights"]

    existing = len(root.findall(".//signal"))
    if existing:
        print(
            f"note: input already has {existing} signals; adding to them",
            file=sys.stderr,
        )

    surface_grid = RoadSurfaceGrid(root)
    approaches = collect_approaches(root)
    synthetic = synthetic_junctions(root)
    lit = [a for a in approaches if a.junction not in synthetic]
    by_junction, matched = build_sides(lit, lights)
    joined, added = (
        (0, 0) if args.no_complete_junctions else complete_sides(lit, by_junction)
    )
    n_sig, n_ref, n_ctl = emit(root, by_junction, surface_grid=surface_grid)
    n_stop, n_stop_ref, n_stop_junc, n_yield, n_yield_ref, n_yield_junc = (
        (0, 0, 0, 0, 0, 0)
        if args.no_stop_signs
        else emit_stop_signs(
            root,
            approaches,
            set(by_junction),
            surface_grid=surface_grid,
            synthetic=synthetic,
        )
    )
    n_spd, n_spd_ref = (
        (0, 0)
        if args.no_speed_limits
        else emit_speed_limits(root, surface_grid=surface_grid)
    )

    # Check how many emitted <signal> poles still sit inside a driving lane at
    # their own level (a lane on a viaduct above the pole does not count).
    in_lane = 0
    for rd in root.findall("road"):
        for sg in rd.findall("signals/signal"):
            s_sig = float(sg.get("s"))
            rx, ry, rhdg = road_point_at_s(rd, s_sig)
            px, py = odr_lateral_point(rx, ry, rhdg, float(sg.get("t")))
            if surface_grid.min_clearance(px, py, road_elevation_at_s(rd, s_sig)) < 0.0:
                in_lane += 1

    out = args.output or args.xodr.rsplit(".", 1)[0] + "-signals.xodr"
    indent(root)
    ET.ElementTree(root).write(out, encoding="utf-8", xml_declaration=True)

    n_junc = len(root.findall("junction"))
    print(f"wrote {out}")
    print(
        f"  approaches found      : {len(approaches):,} "
        f"({len(approaches) - len(lit):,} at {len(synthetic):,} fork/merge junctions)"
    )
    print(f"  lights matched        : {matched:,} / {len(lights):,}")
    print(f"  signals emitted       : {n_sig:,}")
    print(f"  lane references       : {n_ref:,}")
    print(f"  controllers (phases)  : {n_ctl:,}")
    print(f"  junctions signalised  : {len(by_junction):,} / {n_junc:,}")
    print(
        f"  completed junctions   : {joined:,} lanes joined an authored side, "
        f"{added:,} sides given a light Epic did not author"
    )
    governed = {
        r.get("id")
        for r in root.findall("road")
        if r.find("signals/signal") is not None
        or r.find("signals/signalReference") is not None
    }
    bare = sum(
        1 for a in approaches if a.junction in by_junction and a.road_id not in governed
    )
    print(f"  uncontrolled approaches at signalised junctions: {bare:,}")
    print(
        f"  stop signs emitted    : {n_stop:,} (+ {n_stop_ref:,} lane refs) "
        f"across {n_stop_junc:,} unsignalised junctions"
    )
    print(
        f"  yield signs emitted   : {n_yield:,} (+ {n_yield_ref:,} lane refs) "
        f"across {n_yield_junc:,} merge junctions"
    )
    print(f"  speed limits emitted  : {n_spd:,} (+ {n_spd_ref:,} lane refs)")
    print(f"  poles inside lanes    : {in_lane:,}")
    if not n_sig:
        print(
            "  NO SIGNALS EMITTED - check the lights file matches this map",
            file=sys.stderr,
        )
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
