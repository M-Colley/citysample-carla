#!/usr/bin/env python3
"""
carla_junction_safety.py - measure how Mass traffic treats CARLA cars and pedestrians.

Records every Mass proxy, CARLA vehicle and walker around one junction, then
reports, for everything within 80 m of the junction centre:

  stops       Mass stop episodes (>= 2 s below 0.3 m/s) by cause: red light,
              queue (a vehicle in the 12 m forward corridor), pedestrian (a
              walker in it), junction, or unexplained. "_near_carla" marks a
              stop with a CARLA car within 12 m that is not in the corridor:
              the "Mass car stops beside a CARLA car" report.
  contacts    vehicle footprints overlapping while moving apart or together
              faster than 1 m/s (Mass-Mass), or at all (Mass-CARLA), and near
              misses (< 1 m apart, closing faster than 3 m/s). An overlap that
              begins when an actor jumps (the oncoming scenario putting a car
              back at its start) is not counted until the pair separates.
              Mass-CARLA contacts are split by whose own motion over the
              CLOSE_LOOKBACK_S before closed the gap.
  turns       Mass traversals of the junction by movement, and how many
              stopped inside or were in a contact / near miss (issue #18).
  peds        moving vehicle within 0.25 m (contact) or 1 m (near miss) of a
              pedestrian (issue #16).
  green       pedestrians standing in the straight path of an approach 0, 3
              and 6 s after its light turned green (issue #17).
  brakes      Mass decelerations above 6 m/s^2.

Scenarios use Small_City_LVL traffic-light actor ids. Start the server with
the bridge in mode 2 (CARLA lights drive Mass traffic):

    powershell -File tools\\Run-CarlaCity.ps1 -ExecCmds "carla.MassBridge.Enable 1","carla.MassBridge.SyncTrafficLights 2"

  adjacent   hero parked in the middle (or right) lane 35 m before the
             multi-lane approach nearest light 62
  waiting    hero waiting to turn left 5 m past the stop line of light 170
  oncoming   autopilot CARLA cars drive straight through junction 170
  crosswalk  no CARLA car; camera above junction 109 (side road light 117)

    python tools/carla_junction_safety.py --scenario all --label before
    python tools/carla_junction_safety.py --reanalyze --label before
    python tools/carla_junction_safety.py --selftest

Mass traffic is not seeded, so compare rates from runs of equal length, not
single events. Raw recordings go to logs/junction-safety-<label>-<scenario>.npz
(local only: they hold City Sample positions) and the summary to
logs/junction-safety-<label>.json.
"""

from __future__ import annotations

import argparse
import collections
import json
import math
import sys
import time
from pathlib import Path

import numpy as np
from shapely.geometry import Point, Polygon

SCENARIOS = {"adjacent": 62, "waiting": 170, "oncoming": 170, "crosswalk": 109}
STOP_SPEED, STOP_MIN_S, LONG_STOP_S = 0.3, 2.0, 8.0
# Mass lanes end up to ~4 m past the CARLA stop line, so a Mass car waiting at
# red can have its front that far beyond it.
STOP_LINE_OVERSHOOT_M = 4.0
# The oncoming scenario teleports CARLA cars back to their start. A jump is a
# step longer than TELEPORT_JUMP_M and than 3x what the recorded speed covers;
# footprints that overlap within TELEPORT_GRACE_S of a jump are not contacts.
TELEPORT_JUMP_M, TELEPORT_GRACE_S = 2.0, 1.5
# The oncoming scenario resets a car this far from the junction centre, once it
# has also driven RESET_TRAVEL_M from its start.
RESET_RADIUS_M, RESET_TRAVEL_M = 75.0, 60.0
CORRIDOR_M, FOCUS_M = 12.0, 80.0
CLOSE_LOOKBACK_S = 1.5
# A car whose velocity along its heading is below -REVERSE_MPS is reversing.
REVERSE_MPS = 0.2
REPO = Path(__file__).resolve().parent.parent
LOGS = REPO / "logs"


def box(x, y, yaw, ex, ey, fwd0=None, fwd1=None):
    """Oriented rectangle; with fwd0/fwd1 the local x range is [fwd0, fwd1]."""
    c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    x0, x1 = (-ex, ex) if fwd0 is None else (fwd0, fwd1)
    pts = [
        (x + c * dx - s * dy, y + s * dx + c * dy)
        for dx, dy in ((x1, ey), (x1, -ey), (x0, -ey), (x0, ey))
    ]
    return Polygon(pts)


def wrap(deg):
    return (deg + 180.0) % 360.0 - 180.0


def kind_of(type_id):
    if type_id.startswith("vehicle.mass"):
        return "mass_veh"
    if type_id.startswith("walker.mass"):
        return "mass_ped"
    if type_id.startswith("vehicle."):
        return "carla_veh"
    if type_id.startswith("walker."):
        return "carla_ped"
    return None


def to_json(o):
    if hasattr(o, "item"):
        return o.item()
    if isinstance(o, collections.Counter):
        return dict(o)
    return str(o)


# ---------------------------------------------------------------- recording
def same_dir_lanes(carla, w):
    lanes = [w]
    for side in ("get_left_lane", "get_right_lane"):
        cur = w
        while (
            (cur := getattr(cur, side)()) is not None
            and cur.lane_type == carla.LaneType.Driving
            and cur.lane_id * w.lane_id > 0
            and all(cur.lane_id != x.lane_id for x in lanes)
        ):
            if side == "get_left_lane":
                lanes.insert(0, cur)
            else:
                lanes.append(cur)
    return lanes


def light_meta(carla, lights, group_ids):
    """Stop lines of every light; straight-ahead path polygons for the group."""
    meta = {}
    for tl in lights:
        stops, polys = [], []
        for w in tl.get_stop_waypoints():
            f = w.transform.get_forward_vector()
            n = max(math.hypot(f.x, f.y), 1e-6)
            stops.append(
                [w.transform.location.x, w.transform.location.y, f.x / n, f.y / n]
            )
            if tl.id in group_ids:
                for ln in same_dir_lanes(carla, w):
                    t = ln.transform
                    p = box(
                        t.location.x,
                        t.location.y,
                        t.rotation.yaw,
                        0,
                        ln.lane_width / 2 + 0.3,
                        -1.0,
                        30.0,
                    )
                    polys.append(list(p.exterior.coords))
        meta[str(tl.id)] = {"stops": stops, "green_polys": polys}
    return meta


def record(world, seconds, lights):
    kinds, ext, rows, lstate, times = {}, {}, [], collections.defaultdict(list), []

    def refresh():
        for a in world.get_actors():
            if a.id not in kinds and (k := kind_of(a.type_id)):
                bb = a.bounding_box
                kinds[a.id] = k
                ext[a.id] = (max(bb.extent.x, 0.2), max(bb.extent.y, 0.2))

    t_end, k = None, 0
    while True:
        snap = world.wait_for_tick(10.0)
        ts = snap.timestamp.elapsed_seconds
        t_end = ts + seconds if t_end is None else t_end
        if ts >= t_end:
            break
        if k % 10 == 0:
            refresh()
        for s in snap:
            if s.id in kinds:
                tr, v = s.get_transform(), s.get_velocity()
                rows.append(
                    (
                        k,
                        ts,
                        s.id,
                        tr.location.x,
                        tr.location.y,
                        tr.rotation.yaw,
                        v.x,
                        v.y,
                    )
                )
        for tl in lights:
            lstate[str(tl.id)].append(str(tl.get_state()))
        times.append(ts)
        k += 1
    return kinds, ext, np.array(rows, dtype=float), lstate, np.array(times)


def left_branch(w0, dist=5.0):
    """Junction waypoint `dist` past the stop line on the connection that turns left."""
    best = None
    for w in w0.next(dist):
        cur, steps = w, 0
        while cur.is_junction and steps < 60:
            nx = cur.next(1.0)
            if not nx:
                break
            cur, steps = nx[0], steps + 1
        dyaw = wrap(cur.transform.rotation.yaw - w0.transform.rotation.yaw)
        if best is None or dyaw < best[0]:
            best = (dyaw, w)
    return best


def pick_multilane(carla, lights_all, near_id):
    """The light whose approach 35 m back has the most same-direction lanes, nearest near_id."""
    ref = lights_all[near_id].get_transform().location
    best = None
    for tl in lights_all.values():
        sw = tl.get_stop_waypoints()
        back = sw[0].previous(35.0) if sw else []
        if not back or back[0].is_junction:
            continue
        n = len(same_dir_lanes(carla, back[0]))
        key = (-min(n, 3), tl.get_transform().location.distance(ref))
        if n >= 2 and (best is None or key < best[0]):
            best = (key, tl)
    return best[1] if best else lights_all[near_id]


def spawn(world, bp, tf):
    tf.location.z += 0.4
    return world.try_spawn_actor(bp, tf)


def run_scenario(carla, client, world, name, args):
    lights_all = {t.id: t for t in world.get_actors().filter("traffic.traffic_light")}
    tl = (
        pick_multilane(carla, lights_all, SCENARIOS[name])
        if name == "adjacent"
        else lights_all[SCENARIOS[name]]
    )
    group = tl.get_group_traffic_lights()
    gids = {g.id for g in group}
    stops = [w for g in group for w in g.get_stop_waypoints()]
    centre = np.mean(
        [[w.transform.location.x, w.transform.location.y] for w in stops], axis=0
    )
    near_lights = [
        t
        for t in lights_all.values()
        if math.dist(
            (t.get_transform().location.x, t.get_transform().location.y), centre
        )
        < 250
    ]
    bpl = world.get_blueprint_library()
    bp = (bpl.filter("vehicle.lincoln.mkz*") or bpl.filter("vehicle.*"))[0]
    spawned, starts, info = [], {}, {"light": tl.id, "group": sorted(gids)}
    stop_flag, th = None, None
    try:
        hero_tf = None
        w0 = tl.get_stop_waypoints()[0]
        if name == "adjacent":
            lanes = same_dir_lanes(carla, w0.previous(35.0)[0])
            hero_tf = lanes[len(lanes) // 2].transform
            info["lanes"] = len(lanes)
        elif name == "waiting":
            dyaw, w = left_branch(w0)
            hero_tf = w.transform
            info["left_turn_dyaw"] = round(dyaw, 1)
        if hero_tf is not None:
            bp.set_attribute("role_name", "hero")
            hero = spawn(world, bp, carla.Transform(hero_tf.location, hero_tf.rotation))
            if hero is None:
                raise RuntimeError("could not spawn hero")
            spawned.append(hero)
            hero.apply_control(carla.VehicleControl(hand_brake=True, brake=1.0))
        elif name == "oncoming":
            bp.set_attribute("role_name", "autopilot")
            tm = client.get_trafficmanager(args.tm_port)
            tm.set_random_device_seed(7)
            for w in stops:
                start = w.previous(40.0)[0].transform
                tf = carla.Transform(start.location, start.rotation)
                v = spawn(world, bp, tf)
                if v is None:
                    continue
                spawned.append(v)
                # The reset target is the spawn pose. Read after the settle
                # time, it was wherever the car had driven to, sometimes
                # inside the junction.
                starts[v.id] = tf
                v.set_autopilot(True, args.tm_port)
                tm.auto_lane_change(v, False)
                tm.ignore_lights_percentage(v, 0.0)
                tm.vehicle_percentage_speed_difference(v, 0.0)
            info["autopilot_cars"] = len(spawned)
        spec = world.get_spectator()
        spec.set_transform(
            carla.Transform(
                carla.Location(centre[0], centre[1], 45.0), carla.Rotation(pitch=-89)
            )
        )
        time.sleep(args.settle)
        if (
            name == "oncoming"
        ):  # put autopilot cars back at their start after they cross
            import threading

            stop_flag = threading.Event()

            def recycle():
                while not stop_flag.wait(1.0):
                    for v in list(spawned):
                        try:
                            loc = v.get_transform().location
                            st = starts[v.id].location
                            # A start near RESET_RADIUS_M would otherwise reset
                            # the car every second, carrying its speed.
                            if (
                                math.dist((loc.x, loc.y), centre) > RESET_RADIUS_M
                                and math.dist((loc.x, loc.y), (st.x, st.y))
                                > RESET_TRAVEL_M
                            ):
                                v.set_transform(starts[v.id])
                                v.set_target_velocity(carla.Vector3D())
                                v.set_target_angular_velocity(carla.Vector3D())
                        except RuntimeError:
                            # Traffic Manager destroys a car idle for 90 s
                            # (BLOCKED_TIME_THRESHOLD); keep recycling the rest.
                            spawned.remove(v)

            th = threading.Thread(target=recycle, daemon=True)
            th.start()
        kinds, ext, rows, lstate, times = record(world, args.seconds, near_lights)
    finally:
        if stop_flag is not None:
            stop_flag.set()
            th.join()
        for v in spawned:
            try:
                if name == "oncoming":
                    v.set_autopilot(False, args.tm_port)
                v.destroy()
            except RuntimeError:
                pass
    meta = {
        "scenario": name,
        "info": info,
        "centre": centre.tolist(),
        "lights": light_meta(carla, near_lights, gids),
        "kinds": {str(a): k for a, k in kinds.items()},
        "ext": {str(a): e for a, e in ext.items()},
        "lstate": lstate,
    }
    path = LOGS / f"junction-safety-{args.label}-{name}.npz"
    np.savez_compressed(path, rows=rows, times=times, meta=np.array(json.dumps(meta)))
    return path


# ---------------------------------------------------------------- analysis
class Recording:
    def __init__(self, path):
        z = np.load(path)
        m = json.loads(str(z["meta"]))
        self.meta, self.times = m, z["times"]
        self.kinds = {int(a): k for a, k in m["kinds"].items()}
        self.ext = {int(a): tuple(e) for a, e in m["ext"].items()}
        self.lstate = m["lstate"]
        self.centre = np.array(m["centre"])
        r = z["rows"]
        self.r = r[np.lexsort((r[:, 2], r[:, 0]))]
        ks = self.r[:, 0].astype(int)
        self.start = np.searchsorted(ks, np.arange(len(self.times) + 1))
        self.series = {}
        ids = self.r[:, 2].astype(np.int64)
        for a in np.unique(ids):
            s = self.r[ids == a]
            self.series[int(a)] = s[np.argsort(s[:, 0])]

    def at(self, k):
        return self.r[self.start[k] : self.start[k + 1]]

    def poly(self, row):
        ex, ey = self.ext[int(row[2])]
        return box(row[3], row[4], row[5], ex, ey)

    def is_veh(self, aid):
        return self.kinds[aid].endswith("veh")

    def focus(self, xy):
        return math.dist(xy, self.centre) < FOCUS_M


def classify_stop(rec, k, row, junction_of):
    aid = int(row[2])
    ex, ey = rec.ext[aid]
    yaw = row[5]
    fwd = np.array([math.cos(math.radians(yaw)), math.sin(math.radians(yaw))])
    pos = row[3:5]
    for lid, lm in rec.meta["lights"].items():
        if lid not in rec.lstate or rec.lstate[lid][k] not in ("Red", "Yellow"):
            continue
        for x, y, fx, fy in lm["stops"]:
            d = np.array([x, y]) - pos
            along, lat = d @ fwd, abs(d[0] * fwd[1] - d[1] * fwd[0])
            if (
                fx * fwd[0] + fy * fwd[1] > 0.8
                and -STOP_LINE_OVERSHOOT_M <= along - ex <= 25.0
                and lat < 8.0
            ):
                return "light"
    corr_v = box(row[3], row[4], yaw, 0, ey + 0.3, ex, ex + CORRIDOR_M)
    corr_p = box(row[3], row[4], yaw, 0, ey + 1.0, ex, ex + CORRIDOR_M)
    near_carla = False
    for o in rec.at(k):
        oid = int(o[2])
        if oid == aid:
            continue
        if rec.kinds[oid] == "carla_veh" and math.dist(o[3:5], pos) < 12.0:
            near_carla = True
        if rec.is_veh(oid) and rec.poly(o).intersects(corr_v):
            return "queue"
        if not rec.is_veh(oid) and corr_p.contains(Point(o[3], o[4])):
            return "pedestrian"
    return ("junction" if junction_of(pos) else "unexplained") + (
        "_near_carla" if near_carla else ""
    )


def stop_episodes(rec, junction_of):
    eps = []
    for aid, s in rec.series.items():
        if rec.kinds[aid] != "mass_veh" or len(s) < 5:
            continue
        spd = np.hypot(s[:, 6], s[:, 7])
        moved = np.maximum.accumulate(spd > 2.0)
        i = 0
        while i < len(s):
            if spd[i] < STOP_SPEED and moved[i] and rec.focus(s[i, 3:5]):
                j = i
                while j + 1 < len(s) and spd[j + 1] < STOP_SPEED:
                    j += 1
                dur = float(s[j, 1] - s[i, 1])
                if dur >= STOP_MIN_S:
                    cause = classify_stop(rec, int(s[i, 0]), s[i], junction_of)
                    eps.append(
                        {
                            "id": aid,
                            "t": round(float(s[i, 1] - rec.times[0]), 1),
                            "dur": round(dur, 1),
                            "cause": cause,
                            "x": round(float(s[i, 3]), 1),
                            "y": round(float(s[i, 4]), 1),
                        }
                    )
                i = j + 1
            else:
                i += 1
    return eps


def is_jump(step, speed, dt):
    """A step no recorded speed explains: TELEPORT_JUMP_M and 3x speed * dt."""
    return (step > TELEPORT_JUMP_M) & (step > 3.0 * speed * dt + 1.0)


def teleported(rec):
    """Per actor, (time, frame) just after each jump (see is_jump)."""
    out = {}
    for aid, s in rec.series.items():
        if len(s) < 2:
            continue
        step = np.hypot(np.diff(s[:, 3]), np.diff(s[:, 4]))
        speed = np.maximum(np.hypot(s[:-1, 6], s[:-1, 7]), np.hypot(s[1:, 6], s[1:, 7]))
        dt = np.diff(rec.times[s[:, 0].astype(int)])
        jump = np.flatnonzero(is_jump(step, speed, dt))
        if len(jump):
            out[aid] = [(rec.times[int(s[j + 1, 0])], int(s[j + 1, 0])) for j in jump]
    return out


def pair_events(rec, junction_of, step=2):
    """Unique vehicle-vehicle and vehicle-pedestrian contact / near-miss pairs."""
    vvc, vvn, vpc, vpn = {}, {}, {}, {}
    jumps = teleported(rec)
    # Pairs whose overlap began at a jump, with the last frame they overlapped.
    inherited = {}

    def just_teleported(aid, k):
        t = rec.times[k]
        return any(0.0 <= t - tj <= TELEPORT_GRACE_S for tj, _ in jumps.get(aid, ()))

    for k in range(0, len(rec.times), step):
        f = rec.at(k)
        if len(f) < 2:
            continue
        xy = f[:, 3:5]
        keep = np.hypot(xy[:, 0] - rec.centre[0], xy[:, 1] - rec.centre[1]) < FOCUS_M
        f, xy = f[keep], xy[keep]
        if len(f) < 2:
            continue
        rad = np.array([math.hypot(*rec.ext[int(a)]) for a in f[:, 2]])
        d = np.linalg.norm(xy[:, None, :] - xy[None, :, :], axis=2)
        for i, j in np.argwhere(np.triu(d < rad[:, None] + rad[None, :] + 1.5, 1)):
            a, b = int(f[i, 2]), int(f[j, 2])
            ka, kb = rec.kinds[a], rec.kinds[b]
            va, vb = rec.is_veh(a), rec.is_veh(b)
            if "mass" not in ka + kb or not (va or vb):
                continue
            if va and vb:
                key = (min(a, b), max(a, b))
                dist = rec.poly(f[i]).distance(rec.poly(f[j]))
                touching = dist <= 0.0
            else:
                vi, pi = (i, j) if va else (j, i)
                key = (int(f[vi, 2]), int(f[pi, 2]))
                dist = rec.poly(f[vi]).distance(Point(f[pi, 3], f[pi, 4]))
                touching = dist < 0.25
            jumped = just_teleported(a, k) or just_teleported(b, k)
            if touching and (jumped or inherited.get(key, -(10**9)) >= k - step):
                inherited[key] = k
                continue
            if jumped:
                continue
            where = "junction" if junction_of((xy[i] + xy[j]) / 2) else "road"
            if va and vb:
                rel = f[j, 6:8] - f[i, 6:8]
                closing = -(rel @ ((xy[j] - xy[i]) / max(d[i, j], 1e-6)))
                tag = "mass-mass" if ka == kb == "mass_veh" else "mass-carla"
                if touching and (tag == "mass-carla" or np.hypot(*rel) > 1.0):
                    vvc.setdefault(key, (f"{tag}@{where}", k))
                elif 0.0 < dist < 1.0 and closing > 3.0:
                    vvn.setdefault(key, (f"{tag}@{where}", k))
            else:
                speed = math.hypot(*f[vi, 6:8])
                tag = f"{rec.kinds[key[0]]}@{where}"
                if touching and speed > 0.5:
                    vpc.setdefault(key, (tag, k))
                elif dist < 1.0 and speed > 2.0:
                    vpn.setdefault(key, (tag, k))
    vvn = {k: v for k, v in vvn.items() if k not in vvc}
    vpn = {k: v for k, v in vpn.items() if k not in vpc}
    return vvc, vvn, vpc, vpn


def turns(rec, junction_of, vvc, vvn):
    out = collections.Counter()
    for aid, s in rec.series.items():
        if rec.kinds[aid] != "mass_veh":
            continue
        idx = np.flatnonzero(
            np.hypot(s[:, 3] - rec.centre[0], s[:, 4] - rec.centre[1]) < 60.0
        )[::5]
        runs, cur = [], []
        for i in idx:
            if junction_of(s[i, 3:5]):
                cur.append(i)
            elif cur:
                runs.append(cur)
                cur = []
        for run in runs:  # only traversals that also left the junction
            if len(run) < 2:
                continue
            dyaw = wrap(s[run[-1], 5] - s[run[0], 5])
            move = "left" if dyaw < -45 else "right" if dyaw > 45 else "straight"
            out[move] += 1
            k0, k1 = s[run[0], 0], s[run[-1], 0]
            spd = np.hypot(s[run[0] : run[-1] + 1, 6], s[run[0] : run[-1] + 1, 7])
            out[move + "_stopped_inside"] += bool((spd < STOP_SPEED).any())
            for evs, tag in ((vvc, "_contact"), (vvn, "_near_miss")):
                out[move + tag] += any(
                    aid in key and k0 <= kk <= k1 for key, (_, kk) in evs.items()
                )
    return dict(out)


def green_peds(rec):
    """Pedestrians inside the straight path of an approach after its green onset."""
    res = collections.defaultdict(list)
    for lid in map(str, rec.meta["info"]["group"]):
        polys = [
            Polygon(p) for p in rec.meta["lights"].get(lid, {}).get("green_polys", [])
        ]
        st = rec.lstate.get(lid, [])
        for k0 in (
            k for k in range(1, len(st)) if st[k] == "Green" and st[k - 1] != "Green"
        ):
            for off in (0.0, 3.0, 6.0):
                k = int(np.searchsorted(rec.times, rec.times[k0] + off))
                if k >= len(rec.times):
                    continue
                n = sum(
                    1
                    for o in rec.at(k)
                    if not rec.is_veh(int(o[2]))
                    and any(p.contains(Point(o[3], o[4])) for p in polys)
                )
                res[f"t+{off:.0f}s"].append(n)
    return {
        k: {
            "onsets": len(v),
            "mean": round(float(np.mean(v)), 2),
            "max": int(max(v)),
            "onsets_with_peds": int(sum(1 for x in v if x)),
        }
        for k, v in res.items()
    }


def hard_brakes(rec, junction_of):
    n = collections.Counter()
    for aid, s in rec.series.items():
        if rec.kinds[aid] != "mass_veh" or len(s) < 5:
            continue
        spd, t = np.hypot(s[:, 6], s[:, 7]), s[:, 1]
        j, last = 0, -1e9
        for i in range(len(s)):
            while j < len(s) and t[j] < t[i] + 0.3:
                j += 1
            if (
                j < len(s)
                and t[i] > last
                and rec.focus(s[i, 3:5])
                and (spd[i] - spd[j]) / (t[j] - t[i]) > 6.0
            ):
                n["junction" if junction_of(s[i, 3:5]) else "road"] += 1
                last = t[j]
    return dict(n)


def reversing(rec, aid, k):
    """Whether aid moved backwards along its own heading at frame k."""
    s = rec.series[aid]
    r = s[min(int(np.searchsorted(s[:, 0], k)), len(s) - 1)]
    yaw = math.radians(r[5])
    return r[6] * math.cos(yaw) + r[7] * math.sin(yaw) < -REVERSE_MPS


def closed_by(rec, a, b, k):
    """Which of a, b closed the gap of their contact at frame k: move one of
    them from CLOSE_LOOKBACK_S earlier to now while holding the other, and
    compare the gap change. None when they already touched back then."""
    k0 = int(np.searchsorted(rec.times, rec.times[k] - CLOSE_LOOKBACK_S))

    def row(aid, kk):
        s = rec.series[aid]
        return s[min(int(np.searchsorted(s[:, 0], kk)), len(s) - 1)]

    a0, a1, b0, b1 = row(a, k0), row(a, k), row(b, k0), row(b, k)
    g0 = rec.poly(a0).distance(rec.poly(b0))
    da = rec.poly(a1).distance(rec.poly(b0)) - g0
    db = rec.poly(a0).distance(rec.poly(b1)) - g0
    if min(da, db) > -0.05:
        return None
    return a if da < db else b


def analyze(path, junction_of):
    rec = Recording(path)
    eps = stop_episodes(rec, junction_of)
    vvc, vvn, vpc, vpn = pair_events(rec, junction_of)
    mass_carla_by = collections.Counter()
    for (a, b), (tag, k) in vvc.items():
        if tag.startswith("mass-carla"):
            who = closed_by(rec, a, b, k)
            label = "neither" if who is None else rec.kinds[who]
            if who is not None and reversing(rec, who, k):
                label += " reversing"
            mass_carla_by[label] += 1
    by = collections.defaultdict(lambda: {"n": 0, "long": 0, "seconds": 0.0})
    for e in eps:
        b = by[e["cause"]]
        b["n"] += 1
        b["long"] += int(e["dur"] >= LONG_STOP_S)
        b["seconds"] = round(b["seconds"] + e["dur"], 1)
    span = float(rec.times[-1] - rec.times[0])
    in_focus = [
        a
        for a, s in rec.series.items()
        if np.any(np.hypot(*(s[:, 3:5] - rec.centre).T) < FOCUS_M)
    ]
    return {
        "scenario": rec.meta["scenario"],
        **rec.meta["info"],
        "seconds": round(span, 1),
        "fps": round(len(rec.times) / max(span, 1e-6), 1),
        "mass_vehicles_in_focus": sum(
            1 for a in in_focus if rec.kinds[a] == "mass_veh"
        ),
        "pedestrians_in_focus": sum(1 for a in in_focus if not rec.is_veh(a)),
        "stops": dict(by),
        "stops_listed": [
            e for e in eps if e["cause"].startswith(("unexplained", "junction"))
        ][:10],
        "vehicle_contacts": collections.Counter(t for t, _ in vvc.values()),
        "mass_carla_contacts_closed_by": mass_carla_by,
        "vehicle_near_misses": collections.Counter(t for t, _ in vvn.values()),
        "turns": turns(rec, junction_of, vvc, vvn),
        "ped_contacts": collections.Counter(t for t, _ in vpc.values()),
        "ped_near_misses": collections.Counter(t for t, _ in vpn.values()),
        "peds_in_path_after_green": green_peds(rec),
        "hard_brakes": hard_brakes(rec, junction_of),
    }


def show(r):
    print(
        f"\n=== {r['scenario']}  light {r['light']} group {r['group']}  {r['seconds']:.0f} s @ {r['fps']} Hz"
        f"  in {FOCUS_M:.0f} m: mass vehicles {r['mass_vehicles_in_focus']}  peds {r['pedestrians_in_focus']}"
    )
    for k in ("lanes", "left_turn_dyaw", "autopilot_cars"):
        if k in r:
            print(f"  {k}: {r[k]}")
    print("  stops by cause (n / >=8 s / seconds):")
    for c, b in sorted(r["stops"].items()):
        print(f"    {c:24s} {b['n']:4d} {b['long']:4d} {b['seconds']:8.1f}")
    for e in r["stops_listed"]:
        print(
            f"      {e['cause']:24s} id {e['id']} t={e['t']}s dur {e['dur']} s at ({e['x']}, {e['y']})"
        )
    print(
        f"  vehicle contacts {dict(r['vehicle_contacts'])}  near misses {dict(r['vehicle_near_misses'])}"
    )
    print(
        f"  Mass-CARLA contacts closed by {dict(r.get('mass_carla_contacts_closed_by', {}))}"
    )
    print(f"  turns {r['turns']}")
    print(
        f"  pedestrian contacts {dict(r['ped_contacts'])}  near misses {dict(r['ped_near_misses'])}"
    )
    print(f"  pedestrians in path after green {r['peds_in_path_after_green']}")
    print(f"  hard brakes (> 6 m/s^2) {r['hard_brakes']}")


def selftest():
    p = box(0, 0, 90, 2, 1)
    assert p.contains(Point(0, 1.9)) and not p.contains(Point(1.9, 0)), (
        "yaw 90 must point +y"
    )
    c = box(0, 0, 0, 0, 1, 2, 14)
    assert c.contains(Point(10, 0)) and not c.contains(Point(1, 0)), (
        "corridor starts at the front"
    )
    assert wrap(350) == -10 and wrap(-190) == 170
    assert is_jump(4.0, 8.0, 0.04) and not is_jump(1.0, 8.0, 0.04), "reset jump"
    assert not is_jump(2.5, 25.0, 0.1), "a fast car between two samples"
    assert to_json(np.int64(3)) == 3 and to_json(collections.Counter(a=1)) == {"a": 1}
    print("selftest ok")
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[1])
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=2000)
    ap.add_argument("--tm-port", type=int, default=8000)
    ap.add_argument("--scenario", default="all", choices=["all", *SCENARIOS])
    ap.add_argument("--seconds", type=float, default=150.0)
    ap.add_argument(
        "--settle", type=float, default=20.0, help="wait after setup before recording"
    )
    ap.add_argument("--label", default="run")
    ap.add_argument(
        "--reanalyze",
        action="store_true",
        help="recompute metrics from saved recordings",
    )
    ap.add_argument("--selftest", action="store_true")
    args = ap.parse_args()
    if args.selftest:
        return selftest()
    try:
        import carla
    except ImportError:
        sys.exit("carla is not importable - build the Python API first")
    client = carla.Client(args.host, args.port)
    client.set_timeout(120.0)
    world = client.get_world()
    cmap = world.get_map()
    print(f"map: {cmap.name}")
    LOGS.mkdir(exist_ok=True)
    jcache = {}

    def junction_of(p):
        key = (round(float(p[0]) / 2), round(float(p[1]) / 2))
        if key not in jcache:
            w = cmap.get_waypoint(
                carla.Location(float(p[0]), float(p[1]), 0.5), project_to_road=True
            )
            jcache[key] = bool(
                w
                and w.is_junction
                and math.dist((w.transform.location.x, w.transform.location.y), p) < 4
            )
        return jcache[key]

    results = []
    for n in list(SCENARIOS) if args.scenario == "all" else [args.scenario]:
        path = LOGS / f"junction-safety-{args.label}-{n}.npz"
        if not args.reanalyze:
            path = run_scenario(carla, client, world, n, args)
        elif not path.exists():
            continue
        r = analyze(path, junction_of)
        show(r)
        results.append(r)
    out = LOGS / f"junction-safety-{args.label}.json"
    out.write_text(json.dumps(results, indent=1, default=to_json))
    print(f"\nwrote {out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
