# Known Limitations & Technical Caveats

Every caveat and measurement listed here was verified on the running CARLA `1.0`
server (`Small_City_LVL` and `Big_City_LVL`), not inferred. Upstream CARLA bugs
and pull requests are tracked in [ISSUES-TO-FILE.md](../ISSUES-TO-FILE.md);
stage-by-stage design notes live in [IMPLEMENTATION-PLAN.md](IMPLEMENTATION-PLAN.md).

---

## 1. Remaining Architectural Caveats

### 1.1 World Partition streaming horizon & initial cell streaming
City Sample streams building, prop, and road geometry around active World
Partition streaming sources (`role_name="hero"` / `ego_vehicle` and the CARLA
spectator pawn, defaulting to `carla.Streaming.HeroRadiusCm` /
`world_settings.tile_stream_distance`).
- **Semantic segmentation during initial streaming**: Distant or not-yet-streamed
  World Partition HLOD proxies (`AWorldPartitionHLOD` and `FastGeoStreaming`
  HLOD1 meshes) explicitly carry `CityObjectLabel::None` (`0`, `Unlabeled`)
  rather than invalid class IDs (`0.00 %` `R > 29` from the very first run;
  `tools/segmentation_census.py` also waits for UE's `GTMaterial` post-process
  PSO to finish compiling on cold boot). While initial cells around `hero` are
  still streaming in, `Unlabeled` starts high on `Big_City_LVL` and settles at
  **`0.0 %–0.2 %`** on `Small_City_LVL` and **`0.4 %`** on `Big_City_LVL` once
  nearby cells load (~20–25 s).
- **Ray-cast queries outside streamed cells**: Calling `world.cast_ray()` or
  `ground_projection()` beyond active streaming sources hits unloaded HLOD space
  unless a streaming source covers that region. Spawn any lightweight CARLA actor
  with `role_name="streaming_anchor"` (or `"streaming_anchor:300"` for a `300 m`
  radius) or run `carla.Streaming.Pin <X_cm> <Y_cm> <Z_cm> [Radius_cm]` to stream
  remote districts without moving `hero` or the spectator (`UCarlaParkedVehiclesAndStreamingSubsystem`).

### 1.2 Mass ECS proxies are read-only and bounded around `hero`
City Sample's ambient vehicles and crowd run in Epic's **Mass ECS**, not as
standard UE `AActor`s:
- **Spatial window & citywide parked cars**: When `-ExecCmds "carla.MassBridge.Enable 1"` is passed,
  `CarlaMassBridge` mirrors up to `150` dynamic vehicles/trailers (`carla.MassBridge.MaxProxies`,
  with per-mesh 3D bounding boxes and `Car`/`Truck`/`Bus` classes) and `100` pedestrians
  (`carla.MassBridge.MaxWalkers`) nearest `role_name="hero"` (or nearest the spectator
  when no `hero` exists; `carla.MassBridge.FollowHero`). Stationary Epic parked cars
  (`FMassTrafficParkedVehicleTag`) are published across the entire map from startup via
  `world.get_environment_objects(carla.CityObjectLabel.Car)` (`carla.MassBridge.ExposeParkedVehicles 1`,
  `1,924` parked vehicles on `Small_City_LVL`).
- **Read-only control**: Proxies live in CARLA's dormant ID range
  (`>= 0x80000000`). Calling `apply_control()` or `set_autopilot()` on a `.mass.`
  actor does not steer Epic's Mass entity.
- **Two-way yielding & pure-CARLA traffic mode**:
  - CARLA's Traffic Manager yields to nearby `.mass.` proxies ([carla#10366](https://github.com/carla-simulator/carla/issues/10366) / [PR #10369](https://github.com/carla-simulator/carla/pull/10369)).
  - `carla.MassBridge.RightOfWay 1` (default) makes ambient MassTraffic vehicles
    yield along their own ZoneGraph lane path. They follow CARLA vehicles ahead
    in that path, stop `1.5 m` behind standing ones, and yield to CARLA
    vehicles, CARLA walkers and `MassCrowd` pedestrians predicted to cross it.
    A CARLA car in the next lane is outside the path, so Mass cars pass it.
  - `carla.MassBridge.ExportCarlaObstacles 1` restores the `v1.4.0` default,
    which publishes CARLA actors into Mass as `FMassTrafficObstacleTag`
    entities. MassTraffic tests those as circles along a straight forward ray,
    so Mass cars stopped beside CARLA cars in other lanes.
  - Use `MassTraffic.NumTrafficVehiclesScale` (e.g. `0.2`) and `carla.MassBridge.CrowdDensityScale` (e.g. `0.05`) in `-ExecCmds` to scale Epic's ambient vehicles and pedestrians independently from the command line, or pass `-StartupCVars "ai.mass.scalability.SpawnDensityMultiplier=0.05"` to `Run-CarlaCity.ps1` (`AMassSpawner::BeginPlay` reads `ai.mass.scalability.SpawnDensityMultiplier` once before `-ExecCmds` runs on Frame 1, so `Run-CarlaCity.ps1` injects it during `PreInit` via `-ini:Engine:[ConsoleVariables]`). Pass `-ExecCmds "carla.MassBridge.DisableMassTraffic 1"` and/or `"carla.MassBridge.DisableMassCrowd 1"` to despawn Epic's ambient populations completely while keeping intersection traffic-light visuals active.

### 1.3 Speed-limit and yield signs vs. City Sample visual street props
Epic's City Sample drives traffic off ZoneGraph lane tags and authors traffic
light data assets, but does not place 3D speed-limit or yield sign props in its
street art.
- `zonegraph_to_roadnetwork.py`, `roadnetwork_to_xodr.py`, and
  `add_signals_to_xodr.py` derive road-class `<speed>` limits (`30–90 km/h`) and
  spawn functional CARLA `traffic.speed_limit.*` (`274`, `country="US"`) and
  `traffic.yield` (`205`) sign actors on the curb (`0` poles inside driving
  lanes), so `vehicle.get_speed_limit()` and Traffic Manager obey them even where
  Epic's static environment art had no painted sign mesh.

### 1.4 Split, merge, and junction lanes stay single-lane `<road>`s
`zonegraph_to_roadnetwork.py` groups co-parallel same-direction non-junction
vehicle lanes (matching vertex counts within `15 cm` of lateral offset and
compatible endpoints) into multi-lane OpenDRIVE `<road>`s (`236` multi-lane
roads / `23,536` lane-change waypoints on `Small_City_LVL`; `1,312` multi-lane
roads / `158,358` lane-change waypoints on `Big_City_LVL`), enabling native
`Waypoint.get_left_lane()` / `get_right_lane()` and Traffic Manager mid-block
lane changes.
- Diverging ramp tapers, turn-pocket flares (`> 15 cm` lateral divergence), and
  junction connecting roads intentionally remain 1-lane `<road>` elements so
  adjacent road meshes never overlap (`--single-lane-roads` restores legacy
  1-lane-per-road export across the entire map if desired).

### 1.5 Junction right of way under `SyncTrafficLights 2`
Epic's signal plans never give two conflicting movements green at once, so
MassTraffic has no yielding rules. CARLA's plan runs permissive left turns and
turns across open crosswalks. `carla.MassBridge.RightOfWay 1` adds those rules
to MassTraffic vehicles within `RightOfWayRadius` (`250 m`) of a CARLA actor or
the spectator. `tools/carla_junction_safety.py --scenario all` measures what
remains (`4 x 150 s` on `Small_City_LVL`, `v1.4.0` -> `v1.5.0`):
- **CARLA cars**: no Mass car closed the gap to a CARLA car (`2 -> 0`).
  Traffic Manager cars closed `6` of the `8` contacts left in the `oncoming`
  scenario: in `4` a Traffic Manager car rolled backwards at `0.3-1.2 m/s`
  while steering into a standing Mass car, and in `2` it drove into a standing
  or braking Mass car. Of the remaining `2`, one pair already touched when
  recording began, and in the other a Traffic Manager car turned into a Mass
  car beside it.
- **Pedestrians**: Mass vehicle-pedestrian contacts `46 -> 0`; green onsets
  with a pedestrian still in the vehicle path `10/60 -> 0/58`.
- **Mass vehicles**: Mass-Mass contacts `24 -> 1`.
- **Crosswalks starved by default CARLA timing**: a crosswalk opens only while
  its crossing approaches stay red for `length /
  carla.MassBridge.CrosswalkWalkSpeed + carla.MassBridge.CrosswalkClearanceMargin`
  (`1.2 m/s`, `1 s`). With CARLA's default light times, `458` and `464` of the
  `694` bound crosswalk lanes on `Small_City_LVL` logged a shorter red window in
  two runs. `378` of them (`22.8-33.6 m`) get `17.0 s` of red and need at least
  `20.0 s`; most others saw `2.0 s` between two conflicting greens. The server
  log lists each such crosswalk once. Lengthen the CARLA light times, or set
  `carla.MassBridge.CrosswalkWalkSpeed 0` for the `v1.4.0` rule, which opens a
  crosswalk whenever its approaches are red.
- **Mass stop positions past the CARLA stop line**: Mass lanes end up to `4 m`
  past the OpenDRIVE stop line, so a Mass car waiting at red can stand where
  turning CARLA cars drive. A Traffic Manager car accelerated into one at
  `10 m/s` in the `oncoming` scenario.
- **No lane change around a standing CARLA car**: a Mass car stops `1.5 m`
  behind a CARLA car standing in its lane and waits until it moves.
  `TrafficSafety` cancels and postpones Mass lane changes within `15 m` along
  and `5.2 m` across of a CARLA vehicle, so the queue stays in that lane.
- **Coverage**: Mass vehicles farther than `RightOfWayRadius` from every CARLA
  actor and the spectator keep Epic's behaviour. Under `SyncTrafficLights 1`
  Epic's own plan avoids the conflicts.

### 1.6 Mass traffic stops under `SyncTrafficLights 1`
With the default `SyncTrafficLights 1`, MassTraffic around the spectator stops
within about 4 minutes of startup on `Small_City_LVL`. Measured with the
spectator at its start position and no CARLA vehicle spawned, the Mass vehicles
among the 150 mirrored ones that moved in 10 s fell from `25/134` at `104 s` of
simulation to `1/147` at `244 s`, and with `carla.MassBridge.RightOfWay 0` from
`40/137` at `103 s` to `0/150` at `243 s`.
- **Where they stop**: once traffic had stopped, `51` of the `63` vehicles
  leading a queue faced a red CARLA light `4-6 m` ahead. A district `760 m`
  away had also stopped (`0/148` moved).
- **Cause**: not identified. `v1.5.0` does not change the Mode 1 light code,
  and `v1.4.0` was not measured.
- **Workaround**: `carla.MassBridge.SyncTrafficLights 2` drives the Mass lights
  from CARLA. In the `4 x 150 s` junction measurement, which ran back to back
  from `70 s` to `758 s` of simulation, Mass vehicles passed the measured
  junction `34-50` times in each scenario. Tools that need moving Mass traffic under
  `SyncTrafficLights 1`, such as `carla_mass_bridge.py --test-yielding`, must
  run within the first `2 min`.

---

## 2. Implementation Traps & Engineering Notes

If you modify the C++ plugins or Python converters, keep these invariants in mind:

1. **Edit `plugins/CarlaMassBridge/` or `$CARLA_DIR`, never `<CitySample>/Plugins/`**:
   The City Sample project holds copies overwritten by `Integrate-CarlaIntoCitySample.ps1`.
2. **Never cache FastGeo tagging state by raw pointer**: World Partition unloads
   and reloads `UFastGeoContainer` instances and the allocator reuses memory
   addresses. `CarlaFastGeoTagger` only memoizes completed containers and mesh
   assets via UE's `FObjectKey` (`ObjectIndex + SerialNumber`), which a reused
   pointer can never match.
3. **Never call `MarkRenderStateDirty(true)` on a `FFastGeoPrimitiveComponent`**:
   Forcing proxy recreation while `ProxyState == Creating` triggers an engine
   assertion (`FastGeoPrimitiveComponent.cpp:331`). `SetCustomPrimitiveData`
   marks render state dirty safely without forcing mid-creation proxy teardown.
4. **Mutate `FMassEntityManager` outside Mass processing scopes**: Synchronous
   `CreateEntity` / `DestroyEntity` calls assert `!EntityManager.IsProcessing()`.
   `UCarlaMassBridgeSubsystem::Tick` syncs CARLA obstacle entities on the game
   thread outside Mass processor execution and guards `IsProcessing()`.
5. **OpenDRIVE junction IDs vs. road IDs**: Stock CARLA's `RoadParser` ignores `elementType="junction"` on road `<link>` elements whenever a `<road>` shares the same numeric `id` ([carla#9869](https://github.com/carla-simulator/carla/issues/9869)). Both `patches/carla-1.0-citysample.patch` (preserving `elementType` in `RoadParser` and `MapBuilder`) and `roadnetwork_to_xodr.py` (offsetting junction IDs above the maximum road ID for unpatched stock CARLA) enforce this invariant.
6. **Pedestrian navmesh path & client ticking**:
   - Stock CARLA's `get_required_files("Nav")` ignores `Saved/Nav/<MapName>.bin` on pre-existing UE levels ([carla#9870](https://github.com/carla-simulator/carla/issues/9870)); `patches/carla-1.0-citysample.patch` fixes `get_required_files` to check `Saved/` first, and `Integrate-CarlaIntoCitySample.ps1` also deploys to `Content/Map/Nav/<MapName>.bin`.
   - Detour crowd simulation runs in the **Python client** inside `world.tick()` / `world.wait_for_tick()`; scripts that only `time.sleep()` will see walkers spawn and stand still.
7. **MassTraffic processor group ordering**: `UMassTrafficUpdateIntersectionsProcessor` runs inside `UE::MassTraffic::ProcessorGroupNames::EndPhysicsIntersectionBehavior`; any processor that actuates `bIsVehicleReadyToUseLane` before intersection evaluation must join `EndPhysicsIntersectionBehavior` alongside `ExecuteBefore` so UE's Mass dependency solver orders it ahead of the group's internal execution.

---

## 3. Previously Known Limitations Now Resolved

| Previously broken / limited | Resolution | Verification tool |
|---|---|---|
| AVs ran visible red lights in light traffic (`MassTraffic` vs. CARLA signal desync, skipped Yellow phases, and `3.0 m` stop-line boxes on `50-90 km/h` arterials) | `UCarlaTrafficLightActuationProcessor` (`EndPhysicsIntersectionBehavior`) repairs `RetimeIntersectionPeriods` flags and actuates signalised phases; `UCarlaTrafficLightSyncProcessor` (`SyncTrafficLights=1` default) freezes CARLA timers, mirrors live `FMassTrafficLight` states (`355/355` on `Small_City_LVL`, `2,175/2,176` across `619` groups on `Big_City_LVL`), extends stop-line trigger boxes to `[s_sig - 10 m, s_sig + 1 m]`, and falls back to `CARLA -> Mass` when `DisableMassTraffic 1` is set: **`0` red-light violations** | `tools/carla_traffic_lights.py --verify-sync` |
| Blinding-white RGB viewport from competing `BP_Carla_Sky` sun ([carla#9866](https://github.com/carla-simulator/carla/issues/9866)) | `ACarlaGameModeBase` detects existing non-CARLA `UDirectionalLightComponent` suns and suppresses `BP_Carla_Sky` automatically (`KeepFallbackSkyOnLitMaps=0` default): **`0.00 %` white saturation** out of the box | `tools/carla_traffic_lights.py --verify-sync` |
| Non-functional rear-view and wing mirrors (matte/un-tilted CARLA vehicle mirror polygons, `r.RayTracing.Culling=3`, `r.RayTracing.Geometry.InstancedStaticMeshes=0`, `MaxIterations=128`, and `LightingMode=0`) | `UCarlaVehicleMirrorSubsystem` (`carla.Mirrors.Enable=1`) extracts left, center, and right mirror panes across CARLA vehicles and drives linear HDR `USceneCaptureComponent2D` render targets while preserving `Car` (`14`) segmentation labels; `Integrate-CarlaIntoCitySample.ps1` enables behind-camera BVH retention, ISM ray tracing, and reflection Hit Lighting | `UCarlaVehicleMirrorSubsystem` |
| `SyncTrafficLights 2` skewed-junction lane clobbering & independent `MassCrowd` crosswalk timers ([#4](https://github.com/M-Colley/citysample-carla/issues/4)) | `UCarlaTrafficLightSyncProcessor` partitions intersection lanes 1-to-1 across CARLA signals, holds `PeriodTimeRemaining` in Mode 2, and gates `UMassCrowdSubsystem` crosswalks from conflicting CARLA phases; `add_signals_to_xodr.py` splits skewed 3-arm controllers into distinct phases | `UCarlaTrafficLightSyncProcessor` |
| CARLA Traffic Manager cars drove through visible STOP signs (`JUNCTION_LOOK_AHEAD = 5 m`, `3 m` stop boxes, and `FastGeo` `SM_StopSign_A` props) ([#5](https://github.com/M-Colley/citysample-carla/issues/5)) | `UCarlaStopSignSubsystem` (`EnforceStopSigns=1`) extends stop trigger boxes `11 m` upstream, binds streamed `SM_StopSign_A` props, and holds approaching CARLA cars on `Red` until stopped (`0.00 m/s` measured) before releasing to `Green` | `UCarlaStopSignSubsystem` |
| Uniform `4.8 x 2.0 x 1.6 m` bounding box across all mirrored Mass vehicles, missing parked cars in CARLA API, and silent `sensor.other.collision` on `MassCrowd` pedestrians ([#6](https://github.com/M-Colley/citysample-carla/issues/6), [#8](https://github.com/M-Colley/citysample-carla/issues/8), [#9](https://github.com/M-Colley/citysample-carla/issues/9)) | Per-mesh 3D bounds + trailer mirroring in `UCarlaMassBridgeSubsystem`, citywide `FMassTrafficParkedVehicleTag` publishing + `streaming_anchor` World Partition pins in `UCarlaParkedVehiclesAndStreamingSubsystem`, and swept OBB-vs-capsule `OnActorHit` events in `UCarlaMassPedestrianCollisionSubsystem` | `carla_mass_bridge.py` |
| Spawn-zone rear-ends and unsignalised cross-traffic collisions with `MassTraffic` ([#7](https://github.com/M-Colley/citysample-carla/issues/7)) | `UCarlaMassTrafficSafetySubsystem` recycles overlapping or unstoppably close Mass vehicles on CARLA spawn, cancels cut-in lane changes, and recycles stalled intersection cars. Since `v1.5.0`, `RightOfWay` makes Mass vehicles yield to crossing CARLA traffic along their lane path (`v1.4.0` clamped swept 2.0 s cross-traffic speeds) | `UCarlaMassTrafficSafetySubsystem` |
| Under `SyncTrafficLights 2`, Mass cars turned into pedestrians on open crosswalks, crosswalks opened with too little red left, Mass left turners did not wait for oncoming traffic, and Mass cars stopped beside CARLA cars in other lanes ([#16](https://github.com/M-Colley/citysample-carla/issues/16), [#17](https://github.com/M-Colley/citysample-carla/issues/17), [#18](https://github.com/M-Colley/citysample-carla/issues/18)) | `CarlaMassRightOfWay` lane-path yielding (`RightOfWay=1`), the crosswalk red-window check (`CrosswalkWalkSpeed`, `CrosswalkClearanceMargin`), and `ExportCarlaObstacles=0`: across `4 x 150 s`, Mass-pedestrian contacts **`46 -> 0`**, Mass-CARLA contacts closed by the Mass car **`2 -> 0`**, Mass-Mass contacts **`24 -> 1`** | `tools/carla_junction_safety.py` |
| `AMassVisualizer` ISM vehicles/pedestrians untagged, dormant `.mass.` proxies accepted `destroy()`, and `CarlaFastGeoTagger` re-swept unregistered containers | `UCarlaMassBridgeSubsystem` tags `AMassVisualizer` ISM components every `0.5 s`; `ActorDispatcher` and `CarlaRecorder` guard `>= DORMANT_ID_BASE`; `CarlaFastGeoTagger` filters `Container->IsRegistered()` | `tools/segmentation_census.py` |
| `get_required_files` ignored `Saved/Nav/`, `GetRandomLocation` failed without sidewalk polys, and `RoadParser` dropped `<link>` `elementType` ([carla#9869](https://github.com/carla-simulator/carla/issues/9869), [#9870](https://github.com/carla-simulator/carla/issues/9870), [#9871](https://github.com/carla-simulator/carla/issues/9871)) | All three fixed in `patches/carla-1.0-citysample.patch` (`CarlaServer.cpp`, `Navigation.cpp`, `RoadParser.cpp`, `MapBuilder.cpp`) | `tools/carla_walkers.py` |
| Ray-cast sensors (LiDAR, radar, `cast_ray`) returned 0 hits or ego self-hits | Named collision channels 8–10 (`SensorObject`, `SensorTrace`, `OverlapChannel`) & `GetOwner()` ignore ([carla#10365](https://github.com/carla-simulator/carla/issues/10365), [PR #10371](https://github.com/carla-simulator/carla/pull/10371)) | `tools/verify_sensors.py` |
| `URayTracer` crashed on `FastGeoStreaming` hits (`Hit.GetComponent() == nullptr`) | Null-safe `ATagger::GetTagOfHit` + FastGeo physics hit resolver ([carla#10364](https://github.com/carla-simulator/carla/issues/10364), [PR #10370](https://github.com/carla-simulator/carla/pull/10370)) | `tools/verify_sensors.py` |
| First-run segmentation `R > 29` (`INVALID` class IDs) & `98.8 %` `Unlabeled` | `CarlaFastGeoTagger` + `ATagger` clear HLOD `CustomPrimitiveData[4..5]` to `0`, `SM_dome` -> `Sky` (`11`), `GTMaterial` PSO warmup: **`0.00 %` `R > 29` on Run 1**, **`0.0 %–0.2 %` / `0.4 %`** settled `Unlabeled` | `tools/segmentation_census.py` |
| Semantic LiDAR `99.1 %` -> `3.3 %` `Unlabeled` | FastGeo hit-label resolver + expanded `ATagger` rules (`Underpass` -> `Bridge`, `Map/Environment` -> `Terrain`): **`1.26 %` `Unlabeled`** on both maps | `tools/verify_sensors.py` |
| No traffic lights, stop signs, yield signs, or speed limits (fixed `30 km/h`) | Harvested `.uasset` lights (`355` / `2,176`) + curbside stop (`193` / `2,109`), yield (`2` / `7`), and US MUTCD speed-limit signs (`197` / `1,357`, `30–90 km/h`, `0` poles in lanes) | `tools/carla_traffic_lights.py` |
| One-lane-per-road OpenDRIVE (`get_left_lane()` / `get_right_lane()` returned `None`, no lane changes) | Co-parallel same-direction lanes grouped into `236` / `1,312` multi-lane `<road>`s (`23,536` / `158,358` lane-change waypoints, `0` junction dead ends, live TM mid-block lane changes) | `tools/zonegraph_to_roadnetwork.py` |
| `map.get_crosswalks()` shifted by `1.75 m` (`<laneOffset>`) | `Map::GetAllCrosswalkZones()` evaluates `GetDirectedPointInNoLaneOffset` + `ApplyLateralOffset(-t)`: **`0.0000 m` median error** across `1,096` / `8,310` crosswalks ([carla#10367](https://github.com/carla-simulator/carla/issues/10367), [PR #10368](https://github.com/carla-simulator/carla/pull/10368)) | `tools/roadnetwork_to_xodr.py` |
| Asymmetric Mass / CARLA yielding & editor-only Mass traffic disable | `RightOfWay=1` makes Mass vehicles follow and stop behind CARLA vehicles in their lane path (Mass brakes `19.2 -> 0.0 km/h` behind a parked `hero` on `v1.5.0`; `v1.4.0` used `ExportCarlaObstacles=1`, `50.2 -> 0.0 km/h`) + `DisableMassTraffic` / `DisableMassCrowd` CVars + `ALSM.cpp` fix ([carla#10366](https://github.com/carla-simulator/carla/issues/10366), [PR #10369](https://github.com/carla-simulator/carla/pull/10369)) | `tools/carla_mass_bridge.py --test-yielding` |
| Synthesised `2.5 m` sidewalk approximations | `xodr_to_recast_obj.py --zonegraph` meshes Epic's `7,846` / `59,384` authored pedestrian lanes (`1` connected island, `30/30` walkers moving) | `tools/carla_walkers.py` |
| `Integrate-CarlaIntoCitySample.ps1 -Undo` left CARLA patch & HKCU engine entry | Added `-RevertCarlaPatch` and `-RemoveEngineRegistration` switches to `-Undo` | `tools/Integrate-CarlaIntoCitySample.ps1` |
