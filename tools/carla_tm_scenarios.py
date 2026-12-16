"""
carla_tm_scenarios.py - Traffic Manager scenarios for the K-turn and collision fixes.

Traffic Manager runs in the client, so these scenarios test the Python wheel
they run with, against any CARLA server and map. Build the wheel from the
patched CARLA checkout (`cmake --build Build --target carla-python-api`) to
test the patch, or from an unpatched one for the baseline.

Scenarios (synchronous mode, 20 Hz, no other traffic needed):

  stuck-timer    A TM car stops 2 m behind a parked car. After 2 s of
                 standstill the parked car leaves for one tick and returns,
                 so the TM car stands still without an emergency stop for
                 that tick. After 8 s the parked car is removed. Counts the
                 ticks on which TM commands reverse in the next 3 s
                 (carla#10482: a K-turn on a timer that ran through the
                 emergency stop).
  reverse-space  A TM car stands 150 deg off its lane heading with a parked
                 car 1 m behind its rear bumper, outside its path. Its
                 misaligned K-turn starts with a reverse phase. Reports the
                 smallest gap to the parked car and whether they touched.
  straddle       A wide parked vehicle stands with its centre in lane A and
                 its side 0.25 m into the TM corridor of lane B. A TM car
                 drives in lane B. Reports whether it stopped or touched
                 (ISSUES-TO-FILE.md Issue 18).
  off-heading    A TM car enters a junction at 10 m/s heading 30 deg off its
                 connection lane, toward a parked car 12 m along its heading.
                 Reports whether it stopped or touched, and with `trace=1`
                 its speed and pedals per tick.

    python tools/carla_tm_scenarios.py --scenario straddle --repeat 3
    python tools/carla_tm_scenarios.py --scenario off-heading --param yaw=20 --param trace=1
    python tools/carla_tm_scenarios.py --selftest

`--param k=v` overrides a scenario's keyword arguments. Touching is measured
from the server's bounding boxes each tick (shapely). Every run restores the
world settings it found.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import time

import carla
from shapely.geometry import Point, Polygon

DT = 0.05
LANDMARK_TYPES = {"1000001", "206", "205"}  # traffic light, stop, yield


def box(actor):
    tf = actor.get_transform()
    bb = actor.bounding_box
    yaw = math.radians(tf.rotation.yaw)
    c, s = math.cos(yaw), math.sin(yaw)
    cx = tf.location.x + c * bb.location.x - s * bb.location.y
    cy = tf.location.y + s * bb.location.x + c * bb.location.y
    ex, ey = bb.extent.x, bb.extent.y
    pts = [(ex, ey), (ex, -ey), (-ex, -ey), (-ex, ey)]
    return Polygon([(cx + c * u - s * v, cy + s * u + c * v) for u, v in pts])


def vlong(actor):
    v, f = actor.get_velocity(), actor.get_transform().get_forward_vector()
    return v.x * f.x + v.y * f.y


def straight_start(cmap, length, need_neighbour=False, used=()):
    """First waypoint (in generate_waypoints order) that starts `length` m of
    straight, junction-free lane without signals; with need_neighbour, the
    lane must have a same-direction driving neighbour along all of it."""
    for wp in cmap.generate_waypoints(10.0):
        if wp.is_junction or wp.lane_type != carla.LaneType.Driving:
            continue
        if any(wp.transform.location.distance(u) < 150 for u in used):
            continue
        yaw0 = wp.transform.rotation.yaw
        ok, cur, travelled = True, wp, 0.0
        while travelled < length:
            nxt = cur.next(2.0)
            if len(nxt) != 1 or nxt[0].is_junction:
                ok = False
                break
            cur = nxt[0]
            travelled += 2.0
            dyaw = (cur.transform.rotation.yaw - yaw0 + 180) % 360 - 180
            if abs(dyaw) > 2.0:
                ok = False
                break
            if need_neighbour and neighbour(cur) is None:
                ok = False
                break
        if not ok:
            continue
        if any(lm.type in LANDMARK_TYPES for lm in wp.get_landmarks(length + 20)):
            continue
        if need_neighbour and neighbour(wp) is None:
            continue
        return wp
    raise RuntimeError("no straight lane found")


def neighbour(wp):
    for side in (wp.get_left_lane(), wp.get_right_lane()):
        if (
            side is not None
            and side.lane_type == carla.LaneType.Driving
            and side.lane_id * wp.lane_id > 0
        ):
            return side
    return None


def offset(tf, forward=0.0, right=0.0, dyaw=0.0, dz=0.3):
    f, r = tf.get_forward_vector(), tf.get_right_vector()
    loc = carla.Location(
        tf.location.x + f.x * forward + r.x * right,
        tf.location.y + f.y * forward + r.y * right,
        tf.location.z + dz,
    )
    rot = carla.Rotation(pitch=0.0, yaw=tf.rotation.yaw + dyaw, roll=0.0)
    return carla.Transform(loc, rot)


class Scene:
    def __init__(self, client, tm_port):
        self.client, self.world = client, client.get_world()
        self.tm = client.get_trafficmanager(tm_port)
        self.tm_port = tm_port
        self.actors = []
        self.lib = self.world.get_blueprint_library()

    def car_bp(self, wide=False):
        bps = [
            b
            for b in self.lib.filter("vehicle.*")
            if b.get_attribute("number_of_wheels").as_int() == 4
        ]
        bps = [b for b in bps if ".mass." not in b.id]
        if wide:
            names = (
                "carlacola",
                "fusorosa",
                "sprinter",
                "ambulance",
                "firetruck",
                "european_hgv",
            )
            for n in names:
                for b in bps:
                    if n in b.id:
                        return b
        for n in ("lincoln.mkz", "tesla.model3", "audi.a2", "toyota.prius"):
            for b in bps:
                if n in b.id:
                    return b
        return bps[0]

    def spawn(self, bp, tf, parked=True):
        if bp.has_attribute("role_name"):
            bp.set_attribute("role_name", "e2e")
        a = self.world.try_spawn_actor(bp, tf)
        if a is None:
            raise RuntimeError(f"spawn failed at {tf.location}")
        self.actors.append(a)
        if parked:
            a.apply_control(carla.VehicleControl(brake=1.0, hand_brake=True))
        return a

    def drive(self, a):
        a.set_autopilot(True, self.tm_port)
        self.tm.auto_lane_change(a, False)
        self.tm.ignore_lights_percentage(a, 100)
        self.tm.ignore_signs_percentage(a, 100)

    def tick(self, n=1):
        for _ in range(n):
            self.world.tick()

    def destroy(self, a):
        a.destroy()
        self.actors.remove(a)

    def clear(self):
        for a in self.actors:
            if a.is_alive:
                a.destroy()
        self.actors.clear()
        self.tick(2)


def stuck_timer(sc, wp, gap=2.0, flicker=1.0):
    """gap > 0: the TM car starts at standstill `gap` m behind the parked car,
    so its first tick may see no hazard yet. gap = 0: it drives up to it.
    flicker > 0: once the TM car has stood 2 s, the parked car leaves its path
    for `flicker` ticks and returns, so the TM car is free at standstill for
    those ticks before the 8 s wait."""
    lead_wp = wp.next(40.0)[0]
    lead = sc.spawn(sc.car_bp(), offset(lead_wp.transform))
    if gap > 0:
        ext = lead.bounding_box.extent.x
        ego = sc.spawn(
            sc.car_bp(),
            offset(lead_wp.previous(2 * ext + gap)[0].transform),
            parked=False,
        )
    else:
        ego = sc.spawn(sc.car_bp(), offset(wp.transform), parked=False)
    sc.tick(5)
    sc.drive(ego)
    moved, still = gap > 0, 0
    for _ in range(int(60 / DT)):
        sc.tick()
        v = ego.get_velocity().length()
        moved = moved or v > 2.0
        still = still + 1 if moved and v < 0.05 else 0
        if flicker > 0 and still * DT >= 2.0:
            home = lead.get_transform()
            lead.set_transform(offset(lead_wp.next(30.0)[0].transform))
            sc.tick(int(flicker))
            lead.set_transform(home)
            flicker, still = 0.0, 0
            continue
        if still * DT >= 8.0:
            break
    standstill = still * DT
    sc.destroy(lead)
    reverse_ticks, min_vlong = 0, 0.0
    for _ in range(int(3 / DT)):
        sc.tick()
        if ego.get_control().reverse:
            reverse_ticks += 1
        min_vlong = min(min_vlong, vlong(ego))
    return {
        "standstill_s": round(standstill, 2),
        "reverse_ticks": reverse_ticks,
        "min_vlong": round(min_vlong, 2),
    }


def reverse_space(sc, wp):
    side = neighbour(wp) or wp.get_left_lane() or wp.get_right_lane()
    # rotate the ego so that its rear points across the lane toward `side`
    right = (
        side is not None
        and (side.transform.location - wp.transform.location).dot(
            wp.transform.get_right_vector()
        )
        > 0
    )
    dyaw = -150.0 if right else 150.0
    ego_tf = offset(wp.next(15.0)[0].transform, dyaw=dyaw)
    bp = sc.car_bp()
    ego = sc.spawn(bp, ego_tf, parked=True)
    ext = ego.bounding_box.extent.x
    # parked car aligned with the lane, moved along the ego's rear axis until
    # the gap between the boxes is 1 m
    lane_rot = wp.transform.rotation
    other = sc.spawn(
        sc.car_bp(),
        carla.Transform(
            offset(ego_tf, forward=-(2 * ext + 4.0), dz=0.0).location, lane_rot
        ),
    )
    sc.tick(2)
    # the gap shrinks as d shrinks: stop at the first d with a gap of 1 m, so
    # the two boxes never overlap
    for k in range(80):
        d = 2 * ext + 4.0 - 0.1 * k
        other.set_transform(
            carla.Transform(offset(ego_tf, forward=-d, dz=0.0).location, lane_rot)
        )
        sc.tick(1)
        if box(ego).distance(box(other)) <= 1.05:
            break
    sc.tick(10)
    ego.apply_control(carla.VehicleControl(brake=0.0, hand_brake=False))
    sc.drive(ego)
    min_gap, touched, reverse_ticks = 99.0, False, 0
    for _ in range(int(12 / DT)):
        sc.tick()
        gap = box(ego).distance(box(other))
        min_gap = min(min_gap, gap)
        touched = touched or gap < 0.02
        if ego.get_control().reverse:
            reverse_ticks += 1
    return {
        "min_gap": round(min_gap, 2),
        "touched": touched,
        "reverse_ticks": reverse_ticks,
    }


def straddle(sc, wp, protrusion=0.25):
    lane_b = wp
    lane_a = neighbour(wp)
    sign = (
        1.0
        if (lane_a.transform.location - lane_b.transform.location).dot(
            lane_b.transform.get_right_vector()
        )
        > 0
        else -1.0
    )
    ego_bp, wide_bp = sc.car_bp(), sc.car_bp(wide=True)
    tf_b = lane_b.next(60.0)[0].transform
    obstacle = sc.spawn(
        wide_bp, offset(tf_b, dz=0.3)
    )  # placed in lane B first to read extents
    ey_obs = obstacle.bounding_box.extent.y
    ego = sc.spawn(ego_bp, offset(lane_b.transform), parked=False)
    ey_ego = ego.bounding_box.extent.y
    # TM corridor half width is the ego's half width; put the obstacle's near
    # side `protrusion` metres inside it, and check its centre is nearer to
    # lane A's centre than to lane B's.
    centre = ey_ego - protrusion + ey_obs
    mid = (lane_b.lane_width + lane_a.lane_width) / 4.0
    obstacle.set_transform(offset(tf_b, right=sign * centre, dz=0.3))
    sc.tick(10)
    sc.drive(ego)
    min_gap, touched, stop_gap = 99.0, False, None
    for _ in range(int(25 / DT)):
        sc.tick()
        gap = box(ego).distance(box(obstacle))
        min_gap = min(min_gap, gap)
        touched = touched or gap < 0.02
        if stop_gap is None and gap < 15 and ego.get_velocity().length() < 0.05:
            stop_gap = gap
    return {
        "centre_offset": round(centre, 2),
        "lane_midline": round(mid, 2),
        "centre_in_lane_a": centre > mid,
        "min_gap": round(min_gap, 2),
        "touched": touched,
        "stopped_at_gap": None if stop_gap is None else round(stop_gap, 2),
    }


def wrap(a):
    return (a + 180.0) % 360.0 - 180.0


def junction_start(cmap, used=()):
    """Start of a straight junction connection lane at least 15 m long."""
    for wp in cmap.generate_waypoints(2.0):
        if not wp.is_junction or wp.lane_type != carla.LaneType.Driving:
            continue
        prev = wp.previous(1.0)
        if not prev or prev[0].is_junction:
            continue
        if any(wp.transform.location.distance(u) < 150 for u in used):
            continue
        end = wp.next(15.0)
        if len(end) != 1 or not end[0].is_junction:
            continue
        if abs(wrap(end[0].transform.rotation.yaw - wp.transform.rotation.yaw)) > 3.0:
            continue
        return wp
    raise RuntimeError("no straight junction lane found")


def off_heading(sc, wp, yaw=30.0, speed=10.0, ahead=12.0, trace=0.0):
    """A TM car enters a junction heading `yaw` deg off its connection lane
    at `speed`, toward a parked car `ahead` m along its heading. Both stand in
    the junction, so the parked car shares the junction's grid."""
    cmap = sc.world.get_map()
    for sign in (1.0, -1.0):
        ego_tf = offset(wp.transform, dyaw=sign * yaw)
        obs_tf = offset(ego_tf, forward=ahead, dz=0.3)
        on = cmap.get_waypoint(obs_tf.location)
        if (
            on is not None
            and on.is_junction
            and on.transform.location.distance(obs_tf.location) < 2.5
        ):
            break
    else:
        raise RuntimeError("obstacle would leave the junction")
    obstacle = sc.spawn(
        sc.car_bp(), carla.Transform(obs_tf.location, wp.transform.rotation)
    )
    ego = sc.spawn(sc.car_bp(), ego_tf, parked=False)
    sc.tick(5)
    f = ego_tf.get_forward_vector()
    sc.drive(ego)
    # The TM holds the start speed, so its speed controller does not brake
    # for the junction's speed limit and hide a hazard brake.
    sc.tm.set_desired_speed(ego, speed * 3.6)
    ego.set_target_velocity(carla.Vector3D(f.x * speed, f.y * speed, 0.0))
    min_gap, touched, min_v_near = 99.0, False, 99.0
    impact_speed, brake_t, estop_t, rows = None, None, None, []
    for k in range(int(8 / DT)):
        sc.tick()
        gap = box(ego).distance(box(obstacle))
        c = ego.get_control()
        if estop_t is None and c.brake > 0.99:
            estop_t = round((k + 1) * DT, 2)
        if trace and k % 2 == 0 and gap < 15.0:
            rows.append(
                [
                    round((k + 1) * DT, 2),
                    round(ego.get_velocity().length(), 2),
                    round(c.throttle, 2),
                    round(c.brake, 2),
                    round(c.steer, 2),
                    round(gap, 2),
                ]
            )
        min_gap = min(min_gap, gap)
        if gap < 0.02 and not touched:
            impact_speed = round(ego.get_velocity().length(), 2)
        touched = touched or gap < 0.02
        if brake_t is None and ego.get_control().brake > 0.3:
            brake_t = round((k + 1) * DT, 2)
        if gap < 3.0:
            min_v_near = min(min_v_near, ego.get_velocity().length())
    lat = abs(
        (obs_tf.location - wp.transform.location).dot(wp.transform.get_right_vector())
    )
    return {
        "obstacle_lateral": round(lat, 2),
        "min_gap": round(min_gap, 2),
        "touched": touched,
        "impact_speed": impact_speed,
        "first_brake_s": brake_t,
        "first_full_brake_s": estop_t,
        "min_speed_within_3m": None if min_v_near == 99.0 else round(min_v_near, 2),
        **({"trace": rows[:30]} if trace else {}),
    }


SCENARIOS = {
    "stuck-timer": (stuck_timer, 70.0, False),
    "reverse-space": (reverse_space, 40.0, False),
    "straddle": (straddle, 90.0, True),
    "off-heading": (off_heading, 0.0, False),
}


class _Fake:
    """Stands in for an actor in the selftest."""

    def __init__(self, x, y, yaw, ex, ey):
        self.tf = carla.Transform(carla.Location(x, y, 0.0), carla.Rotation(yaw=yaw))
        self.bounding_box = carla.BoundingBox(
            carla.Location(), carla.Vector3D(ex, ey, 1.0)
        )

    def get_transform(self):
        return self.tf


def selftest():
    p = box(_Fake(0.0, 0.0, 90.0, 2.0, 1.0))
    assert p.contains(Point(0.0, 1.9)) and not p.contains(Point(1.9, 0.0)), (
        "yaw 90 must point +y"
    )
    gap = box(_Fake(5.0, 0.0, 0.0, 2.0, 1.0)).distance(p)
    assert abs(gap - 2.0) < 1e-6, "gap between boxes"
    assert wrap(350.0) == -10.0 and wrap(-190.0) == 170.0
    north = carla.Transform(carla.Location(), carla.Rotation(yaw=90.0))
    tf = offset(north, forward=2.0, right=1.0, dz=0.0)
    assert abs(tf.location.x + 1.0) < 1e-6 and abs(tf.location.y - 2.0) < 1e-6, (
        "forward and right"
    )
    print("selftest ok")
    return 0


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[1])
    ap.add_argument("--scenario", choices=sorted(SCENARIOS))
    ap.add_argument("--selftest", action="store_true")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=2000)
    ap.add_argument("--tm-port", type=int, default=8000)
    ap.add_argument("--repeat", type=int, default=3)
    ap.add_argument("--json")
    ap.add_argument(
        "--param", action="append", default=[], help="scenario keyword, k=v"
    )
    args = ap.parse_args()
    if args.selftest:
        return selftest()
    if args.scenario is None:
        ap.error("--scenario is required")

    client = carla.Client(args.host, args.port)
    client.set_timeout(60.0)
    world = client.get_world()
    original = world.get_settings()  # a copy: applied unchanged at the end
    sc = Scene(client, args.tm_port)
    fn, length, need = SCENARIOS[args.scenario]
    params = {k: float(v) for k, v in (kv.split("=", 1) for kv in args.param)}
    results = []
    try:
        settings = world.get_settings()
        settings.synchronous_mode = True
        settings.fixed_delta_seconds = DT
        world.apply_settings(settings)
        sc.tm.set_synchronous_mode(True)
        sc.tm.set_random_device_seed(7)
        used = []
        for i in range(args.repeat):
            if args.scenario == "off-heading":
                wp = junction_start(world.get_map(), used)
            else:
                wp = straight_start(world.get_map(), length, need, used)
            used.append(wp.transform.location)
            spectator = world.get_spectator()
            spectator.set_transform(offset(wp.transform, forward=20.0, dz=40.0))
            sc.tick(int(5 / DT))  # let the cells around the spot stream in
            t0 = time.time()
            try:
                r = fn(sc, wp, **params)
            finally:
                sc.clear()
            r.update(
                run=i,
                road=wp.road_id,
                lane=wp.lane_id,
                wall_s=round(time.time() - t0, 1),
            )
            print(json.dumps(r), flush=True)
            results.append(r)
    finally:
        sc.clear()
        sc.tm.set_synchronous_mode(False)
        world.apply_settings(original)
    print(f"client {carla.__file__}")
    if args.json:
        with open(args.json, "w") as f:
            json.dump({"scenario": args.scenario, "results": results}, f, indent=1)
    return 0


if __name__ == "__main__":
    sys.exit(main())
