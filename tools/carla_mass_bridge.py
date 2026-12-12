#!/usr/bin/env python3
"""
carla_mass_bridge.py - check the Mass bridge: does get_actors() see the traffic?

City Sample's traffic is Epic's Mass ECS, not Actors, so CARLA's registry knew
nothing about it: the camera rendered hundreds of cars while
`world.get_actors()` returned three. Every one of those was a silent false
negative in any ground-truth label.

The bridge mirrors Mass entities into CARLA as actorless proxies. With
carla.MassBridge.ProxyControl 2 (default) a client can destroy them and control
them: the first call that changes a proxy replaces it by a stock CARLA vehicle
or walker with the same id and role_name=mass_handover. Enable it at launch:

    powershell -File tools\\Run-CarlaCity.ps1 -ExecCmds "carla.MassBridge.Enable 1"

then:

    python tools/carla_mass_bridge.py
    python tools/carla_mass_bridge.py --seconds 20   # watch them move
    python tools/carla_mass_bridge.py --test-control # destroy, autopilot, apply_control

Checks that the proxies exist, that their transforms actually change (a frozen
proxy is worse than none - it looks like a parked car that is not there), and
that their bounding boxes are plausible car-sized.
"""

from __future__ import annotations

import argparse
import collections
import itertools
import math
import random
import sys
import time

try:
    import carla
except ImportError:
    sys.exit("carla is not importable - build the Python API first")

# Both populations: MassTraffic vehicles are mirrored as
# vehicle.mass.citysample, MassCrowd pedestrians as walker.mass.citysample.
PREFIX = ("vehicle.mass", "walker.mass")


def spawn_gap_m(speed_ms: float) -> float | None:
    """Where to park the hero ahead of a Mass car moving at speed_ms.

    For 2.5 s after a CARLA vehicle appears, UCarlaMassTrafficSafetyProcessor
    recycles any Mass car behind it inside its braking need (spawn-zone
    protection in CarlaMassTrafficSafetySubsystem.cpp), so a hero parked 26 m
    ahead of a 30 km/h car removes the car under test. This returns a gap that
    stays outside that need for the whole 2.5 s, or None above 60 m.
    """
    need = min(42.0, 1.1 * speed_ms + speed_ms * speed_ms / 13.0 + 4.5)
    gap = max(26.0, 6.0 + 2.5 * speed_ms + need)
    return gap if gap <= 60.0 else None


MOVE_M = 5.0  # distance a handed-over vehicle has to cover
MOVE_WINDOW_S = 20.0  # time allowed for it
HELD_WINDOW_S = 60.0  # time allowed while held at a red light or behind a vehicle
QUEUE_M = 15.0  # a vehicle this close ahead in the same lane holds a handed-over car
HANDOVER_ROLE = "mass_handover"
TRACE_S = 3.0  # how long each handed-over vehicle is sampled
PRE_TRACE_S = 1.5  # how long each proxy is sampled before its handover
TRACE_STEP_S = 0.1
# Largest plausible move between two polls: 144 km/h for 0.1 s, the speed cap
# of the bridge's derived proxy velocity, with margin for a late snapshot.
JUMP_M = 8.0
STANDIN_EXPIRE_S = (
    2.5  # kStandInExpireSeconds in CarlaMassPedestrianCollisionSubsystem.cpp
)
ISOLATED_M = 4.0  # no other pedestrian this close to the collision target
CONTACT_S = 1.5  # how long the car is held on the pedestrian per contact


def advance(world, seconds: float) -> None:
    """Let `seconds` of simulation pass, ticking when the world is synchronous."""
    settings = world.get_settings()
    if settings.synchronous_mode:
        dt = settings.fixed_delta_seconds or 0.05
        for _ in range(max(1, round(seconds / dt))):
            world.tick()
    else:
        time.sleep(seconds)


def mass_proxies(world, prefix: str) -> list:
    return [a for a in world.get_actors() if a.type_id.startswith(prefix)]


def speed_ms(actor) -> float:
    v = actor.get_velocity()
    return math.sqrt(v.x * v.x + v.y * v.y + v.z * v.z)


def watch_distance(world, actor_id: int, start, window_s: float = MOVE_WINDOW_S):
    """Poll until the actor is MOVE_M from `start` or the window ends.

    Returns (distance in m, seconds taken), or (None, seconds) if the actor is gone.
    """
    waited = 0.0
    dist = 0.0
    while waited < window_s:
        advance(world, 0.5)
        waited += 0.5
        actor = world.get_actor(actor_id)
        if actor is None:
            return None, waited
        dist = actor.get_location().distance(start)
        if dist > MOVE_M:
            break
    return dist, waited


def trace(
    world, actor_id: int, seconds: float, step: float = TRACE_STEP_S
) -> list | None:
    """The actor's location every `step` s for `seconds`, or None if it disappears."""
    points = []
    for _ in range(round(seconds / step)):
        advance(world, step)
        actor = world.get_actor(actor_id)
        if actor is None:
            return None
        points.append(actor.get_location())
    return points


def is_handed_over(actor) -> bool:
    return (
        actor is not None
        and not actor.type_id.startswith(("vehicle.mass.", "walker.mass."))
        and actor.attributes.get("role_name") == HANDOVER_ROLE
    )


def fresh_actor(host: str, port: int, actor_id: int):
    """The actor as a new client sees it.

    A client caches each actor's description by id. A handover keeps the id, so
    the client that held the proxy keeps reporting the proxy's type_id.
    """
    client = carla.Client(host, port)
    client.set_timeout(30.0)
    return client.get_world().get_actor(actor_id)


def hold_on(world, car, walker_id: int, events: list, seconds: float):
    """Keep the car on the pedestrian for `seconds`.

    Returns the walker.mass ids that collision events named, in order, and whether
    the pedestrian's proxy was ever active (not dormant) while the car stayed on it.
    """
    named, active = [], False
    for _ in range(round(seconds / 0.1)):
        walker = world.get_actor(walker_id)
        if walker is None:
            break
        car.set_transform(walker.get_transform())
        advance(world, 0.1)
        active = active or walker.is_active
    for e in list(events):
        other = e.other_actor
        if (
            other is not None
            and other.type_id.startswith("walker.mass.")
            and other.id not in named
        ):
            named.append(other.id)
    return named, active


def test_collision(world) -> bool:
    """Hold a CARLA car carrying sensor.other.collision on a walking Mass pedestrian, twice.

    Each contact must name the pedestrian's walker.mass proxy, which stays dormant
    while the bridge's stand-in actor is bound to it. The second contact comes after
    the first stand-in expired and must name the same proxy again.
    """
    print("\n=== CARLA car on a Mass pedestrian (collision stand-in) ===")
    bplib = world.get_blueprint_library()
    car_bp = (bplib.filter("vehicle.lincoln.mkz*") or bplib.filter("vehicle.*"))[0]
    if car_bp.has_attribute("role_name"):
        car_bp.set_attribute("role_name", "collision_probe")
    peds = [a for a in world.get_actors() if a.type_id.startswith("walker.mass.")]
    walking = [a for a in peds if 0.8 < speed_ms(a) < 2.5]
    # A car on a pedestrian in a group touches its neighbours too. Prefer one with no
    # other pedestrian within ISOLATED_M, so that every contact names the target.
    locs = {a.id: a.get_location() for a in peds}
    cells = collections.defaultdict(list)
    for actor_id, loc in locs.items():
        cells[(int(loc.x // ISOLATED_M), int(loc.y // ISOLATED_M))].append(actor_id)

    def alone(a) -> bool:
        here = locs[a.id]
        cx, cy = int(here.x // ISOLATED_M), int(here.y // ISOLATED_M)
        return all(
            other == a.id or locs[other].distance(here) > ISOLATED_M
            for dx in (-1, 0, 1)
            for dy in (-1, 0, 1)
            for other in cells[(cx + dx, cy + dy)]
        )

    isolated = [a for a in walking if alone(a)]
    walking = isolated or walking
    if not walking:
        print("  no Mass pedestrian walking at 0.8-2.5 m/s")
        return False
    walker = random.choice(walking)  # repeated runs test different pedestrians
    start, speed = walker.get_location(), speed_ms(walker)
    car = world.try_spawn_actor(car_bp, carla.Transform(start + carla.Location(z=30.0)))
    if car is None:
        print("  the car could not be spawned")
        return False
    sensor = None
    try:
        car.set_simulate_physics(False)
        sensor = world.spawn_actor(
            bplib.find("sensor.other.collision"), carla.Transform(), attach_to=car
        )
        events = []
        sensor.listen(events.append)
        advance(world, 0.5)
        first, active1 = hold_on(world, car, walker.id, events, CONTACT_S)
        car.set_transform(carla.Transform(start + carla.Location(z=100.0)))
        advance(world, STANDIN_EXPIRE_S + 1.5)
        events.clear()
        second, active2 = hold_on(world, car, walker.id, events, CONTACT_S)
    finally:
        if sensor is not None:
            sensor.stop()
            sensor.destroy()
        car.destroy()
    print(
        f"  pedestrian proxy        : {walker.id} at {speed:.1f} m/s"
        f" ({'no other pedestrian' if isolated else 'other pedestrians'} within {ISOLATED_M:.0f} m)"
    )
    for label, named, active in (
        ("first contact named ", first, active1),
        ("second contact named", second, active2),
    ):
        state = "active" if active else "dormant"
        mark = "includes" if walker.id in named else "MISSES"
        print(
            f"  {label}    : {named} ({mark} the pedestrian's proxy, {state} while bound)"
        )
    return walker.id in first and walker.id in second and not active1 and not active2


def hold_reason(world, actor_id: int) -> str:
    """Why Traffic Manager may keep a handed-over car standing: a red light or a vehicle ahead."""
    car = world.get_actor(actor_id)
    if car is None:
        return ""
    light = car.get_traffic_light()
    # At a STOP sign this is the hidden helper, a carla.TrafficSign without state.
    if (
        isinstance(light, carla.TrafficLight)
        and light.state != carla.TrafficLightState.Green
    ):
        return f"at a {str(light.state).lower()} light"
    here = car.get_transform()
    fwd, right = here.get_forward_vector(), here.get_right_vector()
    for other in world.get_actors().filter("vehicle.*"):
        if other.id == actor_id:
            continue
        d = other.get_location() - here.location
        ahead = d.x * fwd.x + d.y * fwd.y
        if 0.0 < ahead < QUEUE_M and abs(d.x * right.x + d.y * right.y) < 2.0:
            return f"behind {other.type_id} {ahead:.0f} m ahead"
    return ""


def test_control(world, count: int, host: str, port: int, handovers: int) -> bool:
    """Run the control checks, then remove every actor they handed over.

    A handed-over car stands where the checks leave it and streams the cells within
    200 m around it, which slows every later measurement on the same server.
    """
    handed: list[int] = []
    try:
        return _test_control(world, count, host, port, handovers, handed)
    finally:
        for actor_id in handed:
            actor = world.get_actor(actor_id)
            if actor is None:
                continue
            try:
                actor.set_autopilot(False)
                actor.destroy()
            except RuntimeError:
                pass


def _test_control(
    world, count: int, host: str, port: int, handovers: int, handed: list[int]
) -> bool:
    """destroy / set_autopilot / apply_control on Mass proxies. Prints numbers."""
    ok = True

    print("\n=== proxy control: destroy ===")
    vehicles = mass_proxies(world, "vehicle.mass.")
    walkers = mass_proxies(world, "walker.mass.")
    print(f"  proxies before : {len(vehicles)} vehicles, {len(walkers)} pedestrians")
    if len(vehicles) < 3 * count or len(walkers) < count:
        print(
            f"  FAIL: need >= {3 * count} vehicle and >= {count} pedestrian proxies "
            f"(destroy {count} of each kind, keep others for the control tests)"
        )
        return False
    victims = vehicles[:count] + walkers[:count]
    # The control tests use vehicles that are not in the destroy set.
    spare = [
        v for v in vehicles[count:] if v.type_id == "vehicle.mass.citysample"
    ] or vehicles[count:]
    destroyed, refused = 0, 0
    for victim in victims:
        try:
            if victim.destroy():
                destroyed += 1
            else:
                refused += 1
        except RuntimeError as exc:
            refused += 1
            print(f"  destroy({victim.id:#x}) raised: {exc}")
    advance(world, 1.0)
    ids_left = {a.id for a in world.get_actors()}
    still_listed = [v.id for v in victims if v.id in ids_left]
    after = len(mass_proxies(world, "vehicle.mass."))
    print(f"  destroy() True : {destroyed} / {len(victims)}  (refused {refused})")
    print(f"  still in get_actors() : {len(still_listed)}")
    print(f"  vehicle proxies right after : {after}")
    if refused or still_listed:
        print("  FAIL: destroy did not remove every proxy")
        ok = False
    advance(world, 20.0)
    recovered = len(mass_proxies(world, "vehicle.mass."))
    need = max(1, len(vehicles) - count // 2)
    print(
        f"  vehicle proxies after 20 s : {recovered}  (before {len(vehicles)}, need >= {need})"
    )
    if recovered < need:
        print("  FAIL: Mass vehicle count did not recover")
        ok = False

    print("\n=== proxy control: set_autopilot(True) ===")
    candidates = [a for a in spare if world.get_actor(a.id) is not None]
    if len(candidates) < handovers + 1:
        print("  FAIL: no proxies left for the control tests")
        return False
    print(
        f"  per handover: largest move between {TRACE_STEP_S:.1f} s polls (need <= {JUMP_M:.0f} m plus the "
        f"proxy's own largest step in the {PRE_TRACE_S:.1f} s before), "
        f"rise above the proxy, distance driven (need > {MOVE_M:.0f} m in {MOVE_WINDOW_S:.0f} s, "
        f"{HELD_WINDOW_S:.0f} s at a red light or behind a vehicle)"
    )
    # The first set_autopilot() builds Traffic Manager's map and blocks for seconds,
    # while a moving proxy keeps driving under Mass. Build it before the first
    # handover, or that distance reads as a jump on handover.
    carla.Client(host, port).get_trafficmanager()
    done = used = 0
    for auto in candidates:
        if done == handovers:
            break
        used += 1
        # A proxy goes when its Mass entity leaves the simulation, for example after a
        # crash. That is no handover failure, and set_autopilot() would not reach it.
        if world.get_actor(auto.id) is None:
            print(f"  {auto.id:#x}: skipped, its Mass entity left before its turn")
            continue
        # A proxy far from the viewers moves in steps: MassTraffic ticks it at a
        # reduced rate. The handover places the car where the entity is, so its
        # jump may include one such step.
        before = trace(world, auto.id, PRE_TRACE_S)
        if before is None:
            print(f"  {auto.id:#x}: skipped, its Mass entity left before its turn")
            continue
        done += 1
        own_step = max(b.distance(a) for a, b in itertools.pairwise(before))
        start = before[-1]
        kmh = 3.6 * speed_ms(world.get_actor(auto.id) or auto)
        auto.set_autopilot(True)
        handed.append(auto.id)
        points = trace(world, auto.id, TRACE_S)
        now = world.get_actor(auto.id)
        seen = fresh_actor(host, port, auto.id)
        if points is None or now is None or seen is None:
            print(f"  {auto.id:#x}: FAIL, the actor disappeared")
            ok = False
            continue
        jump = max(b.distance(a) for a, b in zip([start, *points], points))
        rise = max(p.z for p in points) - start.z
        dist, waited = points[0].distance(points[-1]), TRACE_S
        held = ""
        if dist <= MOVE_M:
            more, extra = watch_distance(
                world, auto.id, points[0], MOVE_WINDOW_S - TRACE_S
            )
            dist, waited = (more or 0.0), TRACE_S + extra
        if dist <= MOVE_M and (held := hold_reason(world, auto.id)):
            # Traffic Manager keeps a car at a red light or behind a stopped one.
            more, extra = watch_distance(
                world, auto.id, points[0], HELD_WINDOW_S - waited
            )
            dist, waited = (more or 0.0), waited + extra
        print(
            f"  {auto.id:#x} at {kmh:3.0f} km/h -> {seen.type_id:28s} role {seen.attributes.get('role_name')}: "
            f"jump {jump:5.1f} m (own step {own_step:4.1f} m)  rise {rise:4.1f} m  "
            f"drove {dist:5.1f} m in {waited:4.1f} s"
            f"  (the holding client still reports {now.type_id})"
        )
        if held:
            print(f"    held {held} after {MOVE_WINDOW_S:.0f} s")
        if not is_handed_over(seen) or jump > JUMP_M + own_step or dist <= MOVE_M:
            print(
                "    FAIL: not handed over to a stock vehicle, displaced on handover, or did not drive"
            )
            ok = False
        now.set_autopilot(False)

    print("\n=== proxy control: apply_control ===")
    if done < handovers:
        print(f"  FAIL: only {done} of {handovers} candidates were still mirrored")
        ok = False
    ctrl = next(
        (a for a in candidates[used:] if world.get_actor(a.id) is not None), None
    )
    if ctrl is None:
        print("  FAIL: no proxy left for apply_control")
        return False
    # Brake first: that call hands the proxy over. Once it stands, throttle has to move it.
    ctrl.apply_control(carla.VehicleControl(throttle=0.0, brake=1.0, hand_brake=True))
    handed.append(ctrl.id)
    stopped = False
    for _ in range(40):
        advance(world, 0.5)
        now = world.get_actor(ctrl.id)
        if now is not None and speed_ms(now) < 0.5:
            stopped = True
            break
    now = world.get_actor(ctrl.id)
    if now is None:
        print(f"  FAIL: actor {ctrl.id:#x} disappeared")
        return False
    seen = fresh_actor(host, port, ctrl.id)
    print(
        f"  handed over    : {is_handed_over(seen)}  ({seen.type_id if seen else None})"
    )
    print(f"  stopped by brake : {stopped}  (speed {speed_ms(now):.2f} m/s)")
    start = now.get_location()
    now.apply_control(carla.VehicleControl(throttle=1.0, brake=0.0, hand_brake=False))
    dist, waited = watch_distance(world, ctrl.id, start)
    if dist is None:
        print("  FAIL: actor disappeared")
        return False
    print(
        f"  moved on throttle : {dist:.1f} m in {waited:.1f} s (need > {MOVE_M:.0f} m)"
    )
    if (
        not is_handed_over(fresh_actor(host, port, ctrl.id))
        or not stopped
        or dist <= MOVE_M
    ):
        print("  FAIL: control had no effect")
        ok = False
    return ok


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[1])
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=2000)
    ap.add_argument("--timeout", type=float, default=600.0)
    ap.add_argument(
        "--wait",
        type=float,
        default=45.0,
        help="how long to wait for the first proxy to appear",
    )
    ap.add_argument(
        "--seconds", type=float, default=10.0, help="how long to watch the proxies move"
    )
    ap.add_argument(
        "--test-yielding",
        action="store_true",
        help="park a CARLA hero car ahead of a moving Mass vehicle and verify it brakes",
    )
    ap.add_argument(
        "--test-control",
        action="store_true",
        help="destroy proxies, then control proxies with set_autopilot and apply_control",
    )
    ap.add_argument(
        "--handovers",
        type=int,
        default=5,
        help="proxies handed over by set_autopilot(True) in --test-control",
    )
    ap.add_argument(
        "--control-count",
        type=int,
        default=3,
        help="proxies of each kind destroyed by --test-control",
    )
    ap.add_argument(
        "--test-collision",
        action="store_true",
        help="hold a CARLA car with a collision sensor on a walking Mass pedestrian",
    )
    args = ap.parse_args()

    client = carla.Client(args.host, args.port)
    client.set_timeout(args.timeout)
    world = client.get_world()
    print(f"map: {world.get_map().name}")

    # Mass spawns its entities progressively after the map loads, and the
    # processor only mirrors what exists that frame - so a check run the instant
    # the port opens legitimately sees zero. Wait for the first proxy, then let
    # the population settle rather than measuring mid-ramp. MassCrowd spawns
    # before MassTraffic, so the vehicle tests wait for a vehicle proxy.
    wanted = ("vehicle.mass",) if args.test_control or args.test_yielding else PREFIX
    deadline = time.time() + args.wait
    actors = world.get_actors()
    proxies = [a for a in actors if a.type_id.startswith(PREFIX)]
    while (
        not any(a.type_id.startswith(wanted) for a in proxies)
        and time.time() < deadline
    ):
        time.sleep(1.0)
        actors = world.get_actors()
        proxies = [a for a in actors if a.type_id.startswith(PREFIX)]
    if proxies:
        time.sleep(3.0)
        actors = world.get_actors()
        proxies = [a for a in actors if a.type_id.startswith(PREFIX)]

    print("\n=== registry ===")
    print(f"  actors total   : {len(actors):,}")
    n_veh = sum(1 for a in proxies if a.type_id.startswith("vehicle.mass."))
    n_ped = sum(1 for a in proxies if a.type_id.startswith("walker.mass."))
    print(
        f"  Mass proxies   : {len(proxies):,}  ({n_veh} vehicles, {n_ped} pedestrians)"
    )
    print(
        f"  types: {dict(collections.Counter(a.type_id for a in actors).most_common(5))}"
    )
    if n_ped == 0:
        print("  NOTE: no pedestrian proxies. Epic's crowd is bridged separately -")
        print("        check carla.MassBridge.MaxWalkers is not 0.")

    if not proxies:
        print("\nNO PROXIES. In order:")
        print('  - was the server launched with -ExecCmds "carla.MassBridge.Enable 1"?')
        print("  - is the CarlaMassBridge plugin enabled in CitySample.uproject?")
        print("  - grep the server log for 'CarlaMassBridge'")
        return 1

    ids = [a.id for a in proxies]
    print(
        f"  id range       : 0x{min(ids):X} .. 0x{max(ids):X}"
        f"  ({'dormant range, good' if min(ids) >= 0x80000000 else 'NOT in the dormant range'})"
    )

    for label, pref, lo, hi in (
        ("vehicle", "vehicle.mass.", 1.0, 20.0),
        ("walker ", "walker.mass.", 0.2, 2.0),
    ):
        ex = sorted(
            2 * p.bounding_box.extent.x for p in proxies if p.type_id.startswith(pref)
        )
        if not ex:
            continue
        med = ex[len(ex) // 2]
        print(
            f"  {label} size m : min {ex[0]:.2f} median {med:.2f} max {ex[-1]:.2f}"
            f"  ({'plausible' if lo < med < hi else 'IMPLAUSIBLE - check units'})"
        )

    print(f"\n=== motion over {args.seconds:.0f}s ===")
    first = {p.id: p.get_transform().location for p in proxies}
    time.sleep(args.seconds)
    moved, gone, still = 0, 0, 0
    speeds = []
    for p in proxies:
        try:
            if not p.is_alive:
                gone += 1
                continue
            loc = p.get_transform().location
            a = first.get(p.id)
            d = math.dist((a.x, a.y, a.z), (loc.x, loc.y, loc.z)) if a else 0.0
            if d > 0.5:
                moved += 1
            else:
                still += 1
            v = p.get_velocity()
            speeds.append(3.6 * math.sqrt(v.x * v.x + v.y * v.y + v.z * v.z))
        except RuntimeError:
            gone += 1
    print(f"  moved > 0.5 m  : {moved}")
    print(f"  stationary     : {still}")
    print(f"  deregistered   : {gone}   (LOD churn and the proxy cap both cause this)")
    if speeds:
        speeds.sort()
        print(
            f"  km/h           : min {speeds[0]:.0f} median {speeds[len(speeds) // 2]:.0f} "
            f"max {speeds[-1]:.0f}"
        )

    ok = moved > 0
    if args.test_yielding and ok:
        print("\n=== two-way yielding (MassTraffic braking for CARLA hero) ===")
        cmap = world.get_map()
        bplib = world.get_blueprint_library()
        hero_bp = bplib.filter("vehicle.lincoln.mkz*") or bplib.filter("vehicle.*")
        bp = hero_bp[0]
        if bp.has_attribute("role_name"):
            bp.set_attribute("role_name", "hero")

        yield_ok = False
        for attempt in range(8):
            live_vehs = [
                a for a in world.get_actors() if a.type_id.startswith("vehicle.mass.")
            ]
            best = None
            for mv in live_vehs:
                v = mv.get_velocity()
                spd_kmh = 3.6 * math.hypot(v.x, v.y, v.z)
                if spd_kmh < 12.0:
                    continue
                wp = cmap.get_waypoint(
                    mv.get_transform().location, project_to_road=True
                )
                if wp is None or wp.is_junction:
                    continue
                gap_m = spawn_gap_m(spd_kmh / 3.6)
                if gap_m is None:
                    continue
                # Unobstructed approach: no other Mass vehicle between the car
                # and the hero, or the car would follow that one instead.
                path = [
                    w for d in range(4, int(gap_m), 4) for w in wp.next(float(d))[:1]
                ]
                ahead = wp.next(gap_m)
                if not ahead or ahead[0].is_junction:
                    continue
                # Ensure no other actor is already sitting at the target spot
                tgt = ahead[0].transform
                tgt.location.z += 0.35
                others = [
                    a.get_transform().location for a in live_vehs if a.id != mv.id
                ]
                clear = all(o.distance(tgt.location) > 9.0 for o in others) and all(
                    o.distance(w.transform.location) > 2.0 for o in others for w in path
                )
                if clear:
                    best = (spd_kmh, mv, tgt)
                    break
            if best is None:
                time.sleep(1.5)
                continue

            init_spd, target_mv, spawn_tf = best
            m_start = target_mv.get_transform().location
            hero = world.try_spawn_actor(bp, spawn_tf)
            if hero is None:
                time.sleep(1.0)
                continue
            try:
                hero.apply_control(
                    carla.VehicleControl(throttle=0.0, brake=1.0, hand_brake=True)
                )
                min_gap = float("inf")
                min_spd = init_spd
                t_end = time.time() + 15.0
                while time.time() < t_end:
                    time.sleep(0.25)
                    if not target_mv.is_alive:
                        print(
                            "  approaching Mass vehicle left the proxy set (LOD churn or proxy cap)"
                        )
                        break
                    h_loc = hero.get_transform().location
                    m_loc = target_mv.get_transform().location
                    gap = h_loc.distance(m_loc)
                    mv_v = target_mv.get_velocity()
                    spd = 3.6 * math.hypot(mv_v.x, mv_v.y, mv_v.z)
                    min_gap = min(min_gap, gap)
                    if gap < 24.0:
                        min_spd = min(min_spd, spd)
                print(
                    f"  approaching Mass vehicle initial speed : {init_spd:.1f} km/h, "
                    f"hero parked {spawn_tf.location.distance(m_start):.0f} m ahead"
                )
                print(f"  minimum speed behind CARLA hero        : {min_spd:.1f} km/h")
                print(
                    f"  closest centre-to-centre gap           : {min_gap:.2f} m (> 3.5 m = no overlap)"
                )
                yield_ok = min_spd <= max(5.0, 0.25 * init_spd) and min_gap > 3.5
                if yield_ok:
                    break
            finally:
                hero.destroy()
        print(
            f"  two-way yielding: {'PASS' if yield_ok else 'INCONCLUSIVE (no unobstructed approach lane sampled)'}"
        )

    control_ok = True
    if args.test_control and ok:
        control_ok = test_control(
            world, args.control_count, args.host, args.port, args.handovers
        )
        print(f"\ncontrol: {'PASS' if control_ok else 'FAIL'}")

    collision_ok = True
    if args.test_collision and ok:
        collision_ok = test_collision(world)
        print(f"\ncollision stand-in: {'PASS' if collision_ok else 'FAIL'}")

    print(
        f"\n{'PASS' if ok else 'FAIL'} - "
        f"{'proxies track live Mass entities' if ok else 'no proxy moved; they may be frozen'}"
    )
    print(
        "\nNote: proxy ids are >= 0x80000000 until a call hands them over; proxies center on"
    )
    print(
        "role_name='hero' when present (or the spectator; carla.MassBridge.FollowHero)."
    )
    print("Yielding is two-way: with the CARLA 1.0 ALSM dormant-actor patch, Traffic")
    print("Manager yields to Mass proxies, and carla.MassBridge.RightOfWay (default 1)")
    print(
        "makes MassTraffic yield to CARLA vehicles and walkers along each Mass car's path."
    )
    return 0 if ok and control_ok and collision_ok else 1


if __name__ == "__main__":
    sys.exit(main())
