#!/usr/bin/env python3
"""
record_carla.py - record a video of CARLA driving through the City Sample.

Four synchronised sensor views in one frame, because each one demonstrates a
different thing that had to be fixed to make CARLA work on a map it did not
author:

    RGB                     the City Sample itself, rendered by CARLA
    semantic segmentation   the FastGeo tagger (98.8% -> 0.5% unlabeled)
    depth                   the camera pipeline end to end
    LiDAR, top down         the collision-channel fix (0 -> 230k points)

plus a HUD with speed, the ego's traffic light, and how many vehicles and
pedestrians are within range.

    python tools/record_carla.py --seconds 20 -o citysample-carla.mp4

Runs the world in SYNCHRONOUS mode. That is not a detail: in asynchronous mode
the four sensors deliver whenever they are ready and the panels in one frame
would be from different instants, which looks like a rendering fault. Sync mode
also means the client's tick drives Detour, so walkers actually move (see
tools/carla_walkers.py). The original settings are restored on the way out,
including after an exception - leaving a server in sync mode with no ticking
client makes it look hung to the next person who connects.
"""

from __future__ import annotations

import argparse
import math
import os
import queue
import shutil
import subprocess
import sys
import tempfile

try:
    import carla
except ImportError:
    sys.exit("carla is not importable - build the Python API first")

try:
    import numpy as np
except ImportError:
    sys.exit("record_carla.py needs numpy: pip install numpy")

try:
    from PIL import Image, ImageDraw
except ImportError:
    sys.exit("record_carla.py needs pillow: pip install pillow")

# One quadrant, 16:9. The finished frame is 2x this plus a HUD strip, so 640
# gives 1280x754 and 960 gives 1920x1114. Overridden by --panel-width: the
# per-panel labels and the HUD are drawn at a fixed pixel size, so a larger
# panel is the only way to make them legible after a platform re-encodes the
# video at its own bitrate.
PANEL_W, PANEL_H = 640, 360
LIGHT_COLOUR = {
    "Red": (220, 60, 60),
    "Yellow": (230, 200, 70),
    "Green": (90, 200, 110),
    "Off": (150, 150, 150),
    "Unknown": (150, 150, 150),
    "-": (150, 150, 150),
}


def to_bgra(image) -> np.ndarray:
    """A carla.Image's raw_data as an (H, W, 4) uint8 view."""
    return np.frombuffer(image.raw_data, dtype=np.uint8).reshape(
        (image.height, image.width, 4)
    )


def rgb_of(image, converter=None) -> np.ndarray:
    if converter is not None:
        image.convert(converter)
    # BGRA -> RGB
    return to_bgra(image)[:, :, [2, 1, 0]].copy()


def lidar_topdown(measurement, span_m=60.0) -> np.ndarray:
    """Render a LiDAR sweep as a top-down image, coloured by height."""
    pts = np.frombuffer(measurement.raw_data, dtype=np.float32)
    pts = np.reshape(pts, (-1, 4))[:, :3]
    img = np.zeros((PANEL_H, PANEL_W, 3), dtype=np.uint8)
    if not len(pts):
        return img
    scale = min(PANEL_W, PANEL_H) / span_m
    # CARLA lidar is x forward, y right, z up. Put x up the screen so the view
    # matches the camera panels above it.
    u = (PANEL_W * 0.5 + pts[:, 1] * scale).astype(np.int32)
    v = (PANEL_H * 0.5 - pts[:, 0] * scale).astype(np.int32)
    keep = (u >= 0) & (u < PANEL_W) & (v >= 0) & (v < PANEL_H)
    u, v, z = u[keep], v[keep], pts[keep, 2]
    if not len(u):
        return img
    # Height ramp: ground dark blue, roof level bright.
    t = np.clip((z + 2.0) / 8.0, 0.0, 1.0)
    img[v, u, 0] = (60 + 195 * t).astype(np.uint8)
    img[v, u, 1] = (90 + 150 * t).astype(np.uint8)
    img[v, u, 2] = (200 - 60 * t).astype(np.uint8)
    return img


def take(q: queue.Queue, frame: int, timeout: float = 20.0):
    """The measurement this sensor made at `frame`, discarding older ones.

    Matched on the frame id, not on queue order. Sensor data streams in
    asynchronously, so a frame from the last settle tick can land after the
    settle loop drained its queue; taking "the next item" then left that one
    panel a tick behind the other three for the entire recording, silently.
    """
    while True:
        data = q.get(timeout=timeout)
        if data.frame >= frame:
            return data


def label_panel(arr: np.ndarray, text: str) -> Image.Image:
    im = Image.fromarray(arr)
    d = ImageDraw.Draw(im)
    d.rectangle([0, 0, PANEL_W - 1, 22], fill=(0, 0, 0))
    d.text((8, 5), text, fill=(235, 235, 235))
    return im


def has_parallel_lane(carla_map, wp) -> bool:
    """True when `wp` (or its exit from a junction) has an adjacent same-way lane."""
    cur = wp
    for _ in range(8):
        if cur is None or not cur.is_junction:
            break
        nxt = cur.next(4.0)
        cur = nxt[0] if nxt else None
    if cur is None:
        return False
    loc = cur.transform.location
    fwd = cur.transform.get_forward_vector()
    rx, ry = -fwd.y, fwd.x
    for side in (-3.6, 3.6):
        probe = carla.Location(loc.x + rx * side, loc.y + ry * side, loc.z)
        cand = carla_map.get_waypoint(
            probe, project_to_road=True, lane_type=carla.LaneType.Driving
        )
        if cand is None or cand.id == cur.id or cand.road_id == cur.road_id:
            continue
        if cand.transform.location.distance(probe) <= 2.0:
            cfwd = cand.transform.get_forward_vector()
            if cfwd.x * fwd.x + cfwd.y * fwd.y > 0.75:
                return True
    return False


def branch_reach(wp, limit: float = 300.0, step: float = 10.0) -> float:
    """How far `wp` can travel along driving successors before hitting a dead end."""
    dist = 0.0
    cur = wp
    while cur is not None and dist < limit:
        nxt = cur.next(step)
        if not nxt:
            break
        cur = nxt[0]
        dist += step
    return dist


class RouteDriver:
    """Drive a vehicle along the OpenDRIVE network with pure pursuit.

    Not carla.Vehicle.set_autopilot(). On the network as first exported, the
    traffic manager destroyed the ego at tick 156 from the first spawn point,
    every time, with no collision. That was the network, not the TM: every
    junction id was also a road id, so CARLA resolved every junction approach
    as a dead end, and the TM removes any vehicle whose path buffer reaches a
    dead end - silently, because osm_mode defaults to on. roadnetwork_to_xodr.py
    now numbers junctions clear of roads; an .xodr exported before that fix
    still behaves this way, and this driver would stop at its first junction.

    Following waypoints also keeps the shot deterministic, and demonstrates the
    thing this whole project exists for: the route comes from the exported road
    network, so if the car drives, the OpenDRIVE is right.
    """

    def __init__(
        self, vehicle, carla_map, world=None, step=2.0, lookahead=6.0, target_kmh=28.0
    ):
        self.v = vehicle
        self.map = carla_map
        self.world = world
        self.step = step
        self.lookahead = lookahead
        self.target = target_kmh
        self.route = []
        self.stopped_ticks = 0
        self._extend(80)

    def _extend(self, n):
        import random

        wp = (
            self.route[-1]
            if self.route
            else self.map.get_waypoint(
                self.v.get_location(),
                project_to_road=True,
                lane_type=carla.LaneType.Driving,
            )
        )
        for _ in range(n):
            if wp is None:
                break
            nxt = wp.next(self.step)
            if not nxt:
                break
            if len(nxt) == 1:
                wp = nxt[0]
            else:
                # Prefer branches that do not terminate at a map-edge dead end
                # and lead onto multi-lane avenues with passing room.
                scored = [
                    (branch_reach(c, 300.0), has_parallel_lane(self.map, c), c)
                    for c in nxt
                ]
                best = max(s for s, _, _ in scored)
                viable = [(m, c) for s, m, c in scored if s >= max(100.0, best - 20.0)]
                multi = [c for m, c in viable if m]
                pool = multi or [c for _, c in viable] or nxt
                wp = random.choice(pool)
            self.route.append(wp)

    def _try_adjacent_lane(self, loc, fwd) -> bool:
        """Switch to a parallel driving lane when blocked by a stationary vehicle."""
        right_x, right_y = -fwd.y, fwd.x
        others = list(self.world.get_actors().filter("vehicle.*")) if self.world else []
        for side in (-3.6, 3.6, -7.0, 7.0):
            probe = carla.Location(
                loc.x + fwd.x * 9.0 + right_x * side,
                loc.y + fwd.y * 9.0 + right_y * side,
                loc.z,
            )
            cand = self.map.get_waypoint(
                probe, project_to_road=True, lane_type=carla.LaneType.Driving
            )
            if cand is None or cand.transform.location.distance(probe) > 2.2:
                continue
            cfwd = cand.transform.get_forward_vector()
            if cfwd.x * fwd.x + cfwd.y * fwd.y < 0.75:
                continue
            if branch_reach(cand, 200.0) < 150.0:
                continue
            cloc = cand.transform.location
            if any(
                o.id != self.v.id and o.get_location().distance(cloc) < 6.0
                for o in others
            ):
                continue
            self.route = [cand]
            self._extend(80)
            return True
        return False

    def tick(self):
        loc = self.v.get_location()
        # Drop waypoints already passed, then aim at one `lookahead` ahead.
        while (
            self.route
            and self.route[0].transform.location.distance(loc) < self.lookahead
        ):
            self.route.pop(0)
        if len(self.route) < 20:
            self._extend(60)
        if not self.route:
            self.v.apply_control(carla.VehicleControl(throttle=0.0, brake=1.0))
            return
        aim = self.route[0].transform.location

        fwd = self.v.get_transform().get_forward_vector()
        dx, dy = aim.x - loc.x, aim.y - loc.y
        n = math.hypot(dx, dy) or 1.0
        dx, dy = dx / n, dy / n
        # Signed angle between where we point and where we want to go. The z of
        # the 2-D cross product gives the sign; atan2 with the dot gives the
        # magnitude, and is stable where a bare asin is not.
        cross = fwd.x * dy - fwd.y * dx
        dot = max(-1.0, min(1.0, fwd.x * dx + fwd.y * dy))
        steer = max(-1.0, min(1.0, math.atan2(cross, dot) * 1.6))

        vel = self.v.get_velocity()
        kmh = 3.6 * math.sqrt(vel.x**2 + vel.y**2 + vel.z**2)
        # Ease off in corners, or it understeers wide at every junction.
        want = self.target * (1.0 - 0.55 * min(1.0, abs(steer)))

        # Yield to vehicles ahead in our lane (including Mass proxies when the
        # Mass bridge is enabled) and to red traffic lights.
        right_x, right_y = -fwd.y, fwd.x
        gap = 999.0
        if self.world is not None:
            for other in self.world.get_actors().filter("vehicle.*"):
                if other.id == self.v.id:
                    continue
                oloc = other.get_location()
                ox, oy, oz = oloc.x - loc.x, oloc.y - loc.y, oloc.z - loc.z
                if abs(oz) > 3.0:
                    continue
                ahead = ox * fwd.x + oy * fwd.y
                lateral = abs(ox * right_x + oy * right_y)
                if 1.5 < ahead < gap and lateral < 2.2:
                    gap = ahead
        at_red = ego_light_state(self.v) == "Red"
        if kmh < 1.0 and not at_red:
            self.stopped_ticks += 1
        else:
            self.stopped_ticks = 0

        if self.stopped_ticks >= 160:
            if self._try_adjacent_lane(loc, fwd):
                self.stopped_ticks = 0
                gap = 999.0

        if gap < 8.5 or at_red:
            want = 0.0
        elif gap < 16.0:
            want = min(want, self.target * (gap - 8.5) / 7.5)

        if want <= 0.1:
            throttle, brake = 0.0, 0.65
        else:
            throttle = 0.0 if kmh > want else min(0.75, 0.25 + (want - kmh) * 0.05)
            brake = 0.35 if kmh > want + 6.0 else 0.0
        self.v.apply_control(
            carla.VehicleControl(throttle=throttle, steer=steer, brake=brake)
        )


def ego_light_state(ego) -> str:
    try:
        if not ego.is_at_traffic_light():
            return "-"
        tl = ego.get_traffic_light()
        # At a STOP sign this is the stop-sign subsystem's hidden helper, a
        # carla.TrafficSign without a state.
        return (
            str(tl.get_state()).split(".")[-1]
            if isinstance(tl, carla.TrafficLight)
            else "-"
        )
    except RuntimeError:
        return "-"


def main() -> int:
    # --panel-width rebinds these, and the argparse default below reads them,
    # so the declaration has to come before the first mention either way.
    global PANEL_W, PANEL_H
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[1])
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=2000)
    ap.add_argument("--timeout", type=float, default=600.0)
    ap.add_argument("-o", "--output", default="citysample-carla.mp4")
    ap.add_argument("--seconds", type=float, default=20.0)
    ap.add_argument("--fps", type=int, default=20)
    ap.add_argument("--vehicles", type=int, default=60)
    ap.add_argument("--walkers", type=int, default=40)
    ap.add_argument(
        "--kmh",
        type=float,
        default=28.0,
        help="target speed for the ego's route follower",
    )
    ap.add_argument(
        "--panel-width",
        type=int,
        default=PANEL_W,
        help=f"width of one of the four panels (default {PANEL_W}); "
        f"the frame is 2x this wide. 960 gives a 1920-wide "
        f"frame, which survives re-encoding better",
    )
    ap.add_argument(
        "--settle",
        type=float,
        default=30.0,
        help="seconds of streaming before recording starts; the "
        "world is unlabelled and half-loaded before this",
    )
    ap.add_argument(
        "--no-fix-sun",
        dest="fix_sun",
        action="store_false",
        help="leave the weather alone; by default CARLA's own sun "
        "is put below the horizon so it does not double up "
        "with the one City Sample already has",
    )
    ap.add_argument(
        "--seed",
        type=int,
        default=7,
        help="PRNG seed for choosing the ego spawn point (default 7)",
    )
    ap.add_argument(
        "--gif", action="store_true", help="also write a smaller .gif next to the .mp4"
    )
    ap.add_argument(
        "--gif-start",
        type=float,
        default=0.0,
        help="start offset in seconds for --gif (default 0)",
    )
    ap.add_argument(
        "--gif-seconds",
        type=float,
        default=22.0,
        help="max duration in seconds for --gif so README loops stay under GitHub's 10 MB inline cap (default 22)",
    )
    args = ap.parse_args()

    # Set before anything reads them: the panel helpers and the LiDAR
    # projection all size themselves from these.
    PANEL_W = max(160, args.panel_width - args.panel_width % 2)
    PANEL_H = PANEL_W * 9 // 16
    PANEL_H -= PANEL_H % 2

    # Before anything else: without ffmpeg there is nothing to record INTO,
    # and finding that out after the settle and the drive wastes both.
    if shutil.which("ffmpeg") is None:
        print("ffmpeg is not on PATH - it encodes the video")
        return 1

    client = carla.Client(args.host, args.port)
    client.set_timeout(args.timeout)
    server_version = client.get_server_version()
    world = client.get_world()
    bl = world.get_blueprint_library()
    # Do not start the Traffic Manager when --vehicles 0: with the Mass bridge
    # enabled, ALSM would adopt every dormant vehicle.mass.* proxy.
    tm = client.get_trafficmanager() if args.vehicles > 0 else None

    original = world.get_settings()
    ego = encoder = ffmpeg_log = None
    sensors, vehicles, walkers, controllers = [], [], [], []
    tmpdir = tempfile.mkdtemp(prefix="carla-rec-")
    try:
        # Patched v1.2.0+ servers suppress BP_Carla_Sky automatically on pre-lit
        # levels; --fix-sun remains a harmless fallback for older builds (ISSUES-TO-FILE.md issue 5).
        if args.fix_sun:
            w = world.get_weather()
            w.sun_altitude_angle = -90.0
            w.cloudiness = 15.0
            w.precipitation = 0.0
            w.fog_density = 0.0
            world.set_weather(w)

        spawns = world.get_map().get_spawn_points()
        if not spawns:
            print("no spawn points - is the .xodr installed?")
            return 1

        # --- ego ---------------------------------------------------------
        # bl.filter("vehicle.*")[0] is a Sprinter van, which fills two thirds
        # of a chase camera. Prefer something low.
        import random

        random.seed(args.seed)  # same shot every time, for A/B comparisons
        ego_bp = None
        for want in (
            "vehicle.tesla.model3",
            "vehicle.audi.a2",
            "vehicle.nissan.micra",
            "vehicle.bmw.grandtourer",
            "vehicle.dodge.charger",
        ):
            found = bl.filter(want)
            if found:
                ego_bp = found[0]
                break
        if ego_bp is None:
            ego_bp = bl.filter("vehicle.*")[0]
        # role_name=hero makes the ego a World Partition streaming source, so
        # the city loads around it rather than around the spectator.
        if ego_bp.has_attribute("role_name"):
            ego_bp.set_attribute("role_name", "hero")
        cmap = world.get_map()
        ego_spawn = None
        shuffled = random.sample(spawns, len(spawns))
        for require_multi in (True, False):
            for sp in shuffled:
                start_wp = cmap.get_waypoint(
                    sp.location, project_to_road=True, lane_type=carla.LaneType.Driving
                )
                if start_wp is not None and branch_reach(start_wp, 350.0) < 300.0:
                    continue
                if require_multi and (
                    start_wp is None or not has_parallel_lane(cmap, start_wp)
                ):
                    continue
                ego = world.try_spawn_actor(ego_bp, sp)
                if ego:
                    ego_spawn = sp
                    break
            if ego:
                break
        if ego is None:
            print("could not spawn an ego")
            return 1
        print(f"ego: {ego.type_id}")

        # --- traffic -----------------------------------------------------
        veh_bps = [b for b in bl.filter("vehicle.*") if b.id != ego_bp.id] or [ego_bp]
        # Keep CARLA traffic away from the ego's own spawn. Spawn points sit in
        # clusters, and dropping a dozen cars around a stationary ego produces a
        # pile-up in the first second - the recording then opens on a jam, with
        # a flipped car in shot. The city is already full of Epic's Mass traffic
        # anyway; these are the ones CARLA controls.
        far = [
            sp
            for sp in spawns
            if ego_spawn is None or sp.location.distance(ego_spawn.location) > 120.0
        ]
        for sp in random.sample(far, min(args.vehicles, len(far))):
            v = world.try_spawn_actor(random.choice(veh_bps), sp)
            if v:
                vehicles.append(v)
        print(f"traffic: {len(vehicles)} vehicles")

        walker_bps = list(bl.filter("walker.pedestrian.*"))
        controller_bp = bl.find("controller.ai.walker")
        attempts = 0
        while len(walkers) < args.walkers and attempts < args.walkers * 8:
            attempts += 1
            loc = world.get_random_location_from_navigation()
            if loc is None:
                break
            w = world.try_spawn_actor(random.choice(walker_bps), carla.Transform(loc))
            if w:
                walkers.append(w)
        for w in walkers:
            c = world.try_spawn_actor(controller_bp, carla.Transform(), attach_to=w)
            if c:
                controllers.append(c)
        print(f"pedestrians: {len(walkers)} walkers, {len(controllers)} controllers")

        # --- synchronous mode -------------------------------------------
        # Set this AFTER spawning: try_spawn_actor in sync mode needs a tick to
        # confirm, so spawning a crowd is far slower with it on.
        settings = world.get_settings()
        settings.synchronous_mode = True
        settings.fixed_delta_seconds = 1.0 / args.fps
        world.apply_settings(settings)
        if tm is not None:
            tm.set_synchronous_mode(True)

        driver = RouteDriver(ego, world.get_map(), world=world, target_kmh=args.kmh)
        for v in vehicles:
            v.set_autopilot(True, tm.get_port())
        for c in controllers:
            try:
                c.start()
                dest = world.get_random_location_from_navigation()
                if dest is not None:
                    c.go_to_location(dest)
                c.set_max_speed(1.4)
            except RuntimeError:
                pass

        # --- sensors -----------------------------------------------------
        cam_tf = carla.Transform(
            carla.Location(x=-6.5, z=3.1), carla.Rotation(pitch=-13.0)
        )

        def camera(kind):
            bp = bl.find(f"sensor.camera.{kind}")
            bp.set_attribute("image_size_x", str(PANEL_W))
            bp.set_attribute("image_size_y", str(PANEL_H))
            bp.set_attribute("fov", "90")
            bp.set_attribute("sensor_tick", str(1.0 / args.fps))
            return world.spawn_actor(bp, cam_tf, attach_to=ego)

        rgb = camera("rgb")
        seg = camera("semantic_segmentation")
        dep = camera("depth")

        lidar_bp = bl.find("sensor.lidar.ray_cast")
        for k, v in (
            ("range", "60"),
            ("rotation_frequency", str(args.fps)),
            ("points_per_second", "560000"),
            ("channels", "64"),
            ("upper_fov", "10"),
            ("lower_fov", "-25"),
            ("sensor_tick", str(1.0 / args.fps)),
        ):
            if lidar_bp.has_attribute(k):
                lidar_bp.set_attribute(k, v)
        lid = world.spawn_actor(
            lidar_bp, carla.Transform(carla.Location(z=2.4)), attach_to=ego
        )

        sensors = [rgb, seg, dep, lid]
        queues = {s.id: queue.Queue() for s in sensors}
        for s in sensors:
            s.listen(queues[s.id].put)

        # --- settle ------------------------------------------------------
        print(f"\nstreaming in for {args.settle:.0f}s before recording")
        spectator = world.get_spectator()
        for _ in range(int(args.settle * args.fps)):
            world.tick()
            if ego.is_alive:
                driver.tick()
                # Streaming follows the spectator, so park it on the ego from
                # the very first tick - otherwise the settle loads the world
                # around wherever the spectator happens to be instead.
                tf = ego.get_transform()
                spectator.set_transform(
                    carla.Transform(
                        tf.location + carla.Location(z=4.0),
                        carla.Rotation(pitch=-14.0, yaw=tf.rotation.yaw),
                    )
                )
            for q in queues.values():  # drain, do not accumulate
                while not q.empty():
                    q.get_nowait()
        if not ego.is_alive:
            print("the ego did not survive the settle - nothing to record")
            return 1

        # --- record ------------------------------------------------------
        # Frames go straight into ffmpeg as raw RGB, encoded while the next
        # one renders. Saving a PNG per frame and encoding the sequence after
        # cost ~57 ms of compression per frame inside this synchronous loop,
        # with the server waiting, and ~0.6 MB of disk each - for a video
        # whose pixels come out the same either way.
        size = (PANEL_W * 2, PANEL_H * 2 + 34)
        ffmpeg_log = open(os.path.join(tmpdir, "ffmpeg.log"), "w+b")
        encoder = subprocess.Popen(
            [
                "ffmpeg",
                "-y",
                "-loglevel",
                "error",
                "-f",
                "rawvideo",
                "-pix_fmt",
                "rgb24",
                "-s",
                f"{size[0]}x{size[1]}",
                "-framerate",
                str(args.fps),
                "-i",
                "-",
                # yuv420p + even dimensions, or the file plays nowhere.
                "-vf",
                "scale=trunc(iw/2)*2:trunc(ih/2)*2",
                "-c:v",
                "libx264",
                "-pix_fmt",
                "yuv420p",
                "-crf",
                "20",
                args.output,
            ],
            stdin=subprocess.PIPE,
            stderr=ffmpeg_log,
        )
        total = int(args.seconds * args.fps)
        print(f"recording {total} frames at {args.fps} fps -> {args.output}")
        written = 0
        near_v = near_w = 0
        for n in range(total):
            frame = world.tick()

            # Keep the spectator on the ego. Two reasons, and the second one is
            # not cosmetic: World Partition streams around the spectator, so an
            # ego that drives away from a parked spectator leaves the loaded
            # region - and then drops out of the episode snapshot, at which
            # point the client reports it destroyed and every ego call raises.
            # Following it keeps the geometry loaded where the sensors point.
            if not ego.is_alive:
                print(f"  frame {n}: the ego is gone, stopping early")
                break
            driver.tick()
            tf = ego.get_transform()
            fwd = tf.get_forward_vector()
            spectator.set_transform(
                carla.Transform(
                    tf.location + carla.Location(x=-8.0 * fwd.x, y=-8.0 * fwd.y, z=4.0),
                    carla.Rotation(pitch=-14.0, yaw=tf.rotation.yaw),
                )
            )

            try:
                # Every sensor has sensor_tick == the world step, so each tick
                # yields one frame from each. Take the ones stamped with THIS
                # tick so the four panels are the same instant.
                f_rgb, f_seg, f_dep, f_lid = (
                    take(queues[s.id], frame) for s in (rgb, seg, dep, lid)
                )
            except queue.Empty:
                print(f"  frame {n}: a sensor did not deliver, stopping early")
                break

            panels = [
                label_panel(rgb_of(f_rgb), "sensor.camera.rgb"),
                label_panel(
                    rgb_of(f_seg, carla.ColorConverter.CityScapesPalette),
                    "sensor.camera.semantic_segmentation",
                ),
                label_panel(
                    rgb_of(f_dep, carla.ColorConverter.LogarithmicDepth),
                    "sensor.camera.depth",
                ),
                label_panel(
                    lidar_topdown(f_lid), "sensor.lidar.ray_cast  (top down, 60 m)"
                ),
            ]
            sheet = Image.new("RGB", size, (12, 12, 14))
            for i, p in enumerate(panels):
                sheet.paste(p, ((i % 2) * PANEL_W, (i // 2) * PANEL_H))

            vel = ego.get_velocity()
            kmh = 3.6 * math.sqrt(vel.x**2 + vel.y**2 + vel.z**2)
            light = ego_light_state(ego)
            loc = ego.get_location()
            # Count from the world, not from our own spawn lists: the traffic
            # manager destroys whatever reaches a dead end in the network, and
            # with the Mass bridge on the interesting vehicles are Epic's,
            # which we never spawned at all.
            if n % 5 == 0:
                snap = world.get_actors()
                near_v = sum(
                    1
                    for v in snap.filter("vehicle.*")
                    if v.get_location().distance(loc) < 80.0
                )
                near_w = sum(
                    1
                    for w in snap.filter("walker.*")
                    if w.get_location().distance(loc) < 80.0
                )

            d = ImageDraw.Draw(sheet)
            y = PANEL_H * 2 + 9
            # Say WHOSE count this is: what the CARLA API can see, which is
            # not automatically what is on screen. With the Mass bridge on,
            # Epic's traffic AND crowd are both mirrored in, so these track the
            # city; with it off they count only what this script spawned.
            d.text(
                (10, y),
                f"Epic City Sample  served by CARLA {server_version}   "
                f"{kmh:5.1f} km/h   "
                f"get_actors() within 80 m: {near_v:3d} vehicles, "
                f"{near_w:3d} walkers   frame {n + 1}/{total}",
                fill=(210, 210, 215),
            )
            d.text(
                (sheet.width - 150, y),
                f"traffic light: {light}",
                fill=LIGHT_COLOUR.get(light, (150, 150, 150)),
            )

            try:
                encoder.stdin.write(sheet.tobytes())
            except (BrokenPipeError, OSError):
                print(f"  frame {n}: ffmpeg stopped taking frames, stopping early")
                break
            written += 1
            if (n + 1) % (args.fps * 2) == 0:
                print(f"  {n + 1}/{total}")

        # --- encode ------------------------------------------------------
        try:
            encoder.stdin.close()
        except OSError:
            pass
        rc = encoder.wait()
        encoder = None
        if not written:
            print("no frames recorded")
            if os.path.exists(args.output):
                os.remove(args.output)
            return 1
        if rc != 0:
            ffmpeg_log.seek(0)
            print(
                "ffmpeg failed:\n" + ffmpeg_log.read().decode(errors="replace")[-2000:]
            )
            return 1
        print(
            f"  {written} frames, {args.output}  "
            f"{os.path.getsize(args.output) / 1e6:.1f} MB"
        )

        if args.gif:
            gif = os.path.splitext(args.output)[0] + ".gif"
            print(f"encoding {gif}")
            # Two passes: a palette generated from the whole clip avoids the
            # dithering swim you get from per-frame palettes. Cap duration so
            # long recordings still produce a GitHub-inline-sized (<10 MB) GIF.
            pal = os.path.join(tmpdir, "pal.png")
            trim = []
            if args.gif_start > 0:
                trim += ["-ss", f"{args.gif_start:.2f}"]
            if args.gif_seconds > 0 and args.seconds > args.gif_seconds:
                trim += ["-t", f"{args.gif_seconds:.2f}"]
            subprocess.run(
                [
                    "ffmpeg",
                    "-y",
                    "-loglevel",
                    "error",
                    *trim,
                    "-i",
                    args.output,
                    "-vf",
                    "fps=10,scale=800:-1:flags=lanczos,palettegen",
                    pal,
                ],
                check=True,
            )
            subprocess.run(
                [
                    "ffmpeg",
                    "-y",
                    "-loglevel",
                    "error",
                    *trim,
                    "-i",
                    args.output,
                    "-i",
                    pal,
                    "-lavfi",
                    "fps=10,scale=800:-1:flags=lanczos[x];[x][1:v]paletteuse",
                    gif,
                ],
                check=True,
            )
            print(f"  {gif}  {os.path.getsize(gif) / 1e6:.1f} MB")
        return 0
    finally:
        print("\ncleaning up")
        if encoder is not None:
            # Interrupted mid-recording: let ffmpeg finish what it was given,
            # so the frames recorded so far are still a playable video.
            try:
                encoder.stdin.close()
                encoder.wait(timeout=60)
            except (OSError, subprocess.TimeoutExpired):
                encoder.kill()
        if ffmpeg_log is not None:
            ffmpeg_log.close()  # an open file would pin tmpdir on Windows
        for s in sensors:
            try:
                s.stop()
            except RuntimeError:
                pass
        for c in controllers:
            try:
                c.stop()
            except RuntimeError:
                pass
        # Autopilot off before the traffic manager goes async, or it keeps
        # issuing commands for actors that are being destroyed.
        for v in vehicles:
            try:
                v.set_autopilot(False, tm.get_port())
            except RuntimeError:
                pass
        try:
            if tm is not None:
                tm.set_synchronous_mode(False)
        except RuntimeError:
            pass
        try:
            world.apply_settings(original)
        except RuntimeError:
            pass
        try:
            client.apply_batch_sync(
                [
                    carla.command.DestroyActor(a)
                    for a in sensors
                    + controllers
                    + walkers
                    + vehicles
                    + ([ego] if ego else [])
                ],
                True,
            )
        except RuntimeError:
            pass
        shutil.rmtree(tmpdir, ignore_errors=True)


if __name__ == "__main__":
    sys.exit(main())
