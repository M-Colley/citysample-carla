# AGENTS.md

Notes for an AI agent working in this repository. Written by one, after the
mistakes below were made and paid for. Read this before editing anything.

## What this repository is

Tooling that runs Epic's **City Sample** (Unreal Engine 5.8) as a **CARLA
1.0** server, and extracts its road network as multi-lane ASAM OpenDRIVE. It
contains no Epic content and no data derived from it; see [LICENSE](LICENSE).

The three trees you will touch:

| tree | what it is | authoritative? |
|---|---|---|
| this repo | tools, docs, `plugins/CarlaMassBridge`, `patches/` | **yes** |
| your CARLA checkout (`$CARLA_DIR`) | CARLA source; the patch is applied *to* it | yes, for CARLA's own files |
| the City Sample project (`$CITYSAMPLE_DIR`) | where everything is **copied to** and built | **no — it is a build output** |

## The mistake that will cost you the most time

**The City Sample project holds COPIES.** `Integrate-CarlaIntoCitySample.ps1`
copies the CARLA plugins and `plugins/CarlaMassBridge` into it. Edit a file
under `<CitySample>/Plugins/...` and the next integrate silently overwrites it —
or worse, you edit there, rebuild, and the build *succeeds* while your change is
absent, because you edited a copy that was never compiled.

This happened three times during the original work. Twice it was diagnosed as a
bug in the code being edited.

| to change | edit here | then |
|---|---|---|
| traffic-light & STOP sync, Mass bridge/safety/collision/parked cars, streaming anchors, vehicle mirrors, FastGeo tagger | `plugins/CarlaMassBridge/` | re-integrate, **rebuild** |
| anything in CARLA's `Carla` plugin or `LibCarla` | your CARLA checkout, then regenerate `patches/carla-1.0-citysample.patch` | re-integrate, **rebuild** |
| a Python tool | `tools/` | nothing, it runs from here |
| a PowerShell script | `tools/` | nothing |

`Run-CarlaCity.ps1` warns when either plugin source is newer than the project's
copy. Do not ignore that warning.

## The loop

```bash
powershell -File tools\Integrate-CarlaIntoCitySample.ps1   # copies + patches (upgrades older patches cleanly)
powershell -File tools\Integrate-CarlaIntoCitySample.ps1 -BridgeOnly   # only plugins/CarlaMassBridge, ~2 min rebuild
powershell -File tools\Build-CarlaCity.ps1                 # ~45 s for CarlaMassBridge, ~15 min for full Carla
powershell -File tools\Run-CarlaCity.ps1 -ExecCmds "carla.MassBridge.Enable 1"
```

Four things about this loop:

- **Name the checkouts.** The scripts fall back to `C:\carla-ue58\carla` and
  `C:\carla-ue58\UnrealEngine5_carla` and use them without a warning when they
  exist. With more than one CARLA checkout on the machine, pass `-CarlaRoot`
  (`-CarlaRepo` for `Run-CarlaCity.ps1`) and `-EnginePath`, or set `CARLA_DIR`
  and `CARLA_UE_DIR`.

- **Stop the server before integrating.** The running editor holds
  `UnrealEditor-Carla.dll` open; the delete fails halfway and leaves the project
  half-integrated.
- **Integrating deletes the plugins' `Binaries/`.** You must rebuild afterwards,
  even if you changed nothing in C++. Skipping it gives you an editor that
  cannot load the `Carla` module, and `-unattended` suppresses the dialog that
  would tell you.
- **A C++ change is a ~15 minute round trip.** Batch your edits. Before
  rebuilding, re-read what you changed and check it against the headers you are
  calling — a build spent on a typo is fifteen minutes gone.

## Verifying

Never claim something works without running the tool that measures it. Each of
these prints numbers, not a green tick:

```bash
python tools/verify_sensors.py                           # lidar, radar, raytracer, segmentation
python tools/carla_walkers.py --walkers 30               # navmesh, spawning, actual movement
python tools/carla_traffic_lights.py --watch 32 --verify-sync
python tools/carla_mass_bridge.py --test-yielding        # Epic's traffic/crowd + two-way braking
python tools/carla_junction_safety.py --scenario all     # Mode 2 junctions: contacts, left turns, crosswalks
python tools/carla_tm_scenarios.py --scenario straddle   # TM K-turns and lane straddlers, in the wheel it runs with
python tools/segmentation_census.py --settle 25          # RUN IT TWICE, see below
python tools/carla_probe.py                              # what the server is actually serving
python tools/carla_mass_bridge.py --test-control         # destroy() and control handover of Mass proxies
python tools/carla_mass_bridge.py --test-collision       # collision events name the Mass pedestrian, twice
python tools/carla_mass_relink.py --drops 6              # recycled vehicles missing from their lane's links are relocated
python tools/carla_traffic_lights.py --traffic 60 --traffic-seconds 90   # TM cars at red lights and STOP signs
python tools/carla_mass_flow.py --cycles 7               # Mass traffic moving and lights cycling, per ~70 s
python tools/carla_sign_census.py                        # sign actors against the OpenDRIVE signals
python tools/carla_ray_stream.py --distance 700          # cast_ray() far from every streaming source
python tools/carla_tick_rate.py "all|" "capped|carla.MassBridge.MaxProxies 150"   # tick rate per condition
```

Every Python converter has `--selftest` and needs no server.

**Measurements that lie if you take them once:**

- **Anything that needs moving Mass traffic under `SyncTrafficLights 1`**:
  MassTraffic stops within about 4 minutes of startup (`KNOWN-LIMITATIONS.md`
  §1.6), so `carla_mass_bridge.py --test-yielding` reports INCONCLUSIVE when
  run later. Run it within the first 2 minutes, or use `SyncTrafficLights 2`.
- **`segmentation_census.py`**: World Partition cells around `hero` take ~20-25 s
  to finish streaming on cold boot (`Unlabeled` starts high on `Big_City_LVL` and
  settles at `0.0 %-0.4 %` once cells register, with `0.00 %` `R > 29` from Run 1).
  Run it twice.
- **`carla_traffic_lights.py --watch`**: a window under ~25 s can sit inside
  one phase and report "static" for lights that are cycling.
- **Anything spatial**: the Mass bridge mirrors the entities nearest
  `role_name="hero"` (falling back to the spectator). Keep `hero` or the spectator
  parked in a streamed district before counting.
- **Walkers that move** — `carla_walkers.py` passes when walkers walk, and a
  walker on an island walks. Whether pedestrians can reach the rest of the city
  is `xodr_to_recast_obj.py`'s `walkable : N island(s)` line; sidewalks that
  stopped at every junction once made each block side its own island.
- **`carla_tick_rate.py` after other checks**: on the server that had just run
  the control, collision and STOP checks, `Small_City_LVL` ran at `18.3-21.8 Hz`.
  A fresh server ran at `42.6-50.0 Hz`. Measure the tick rate first, on a fresh
  server.
- **The first `set_autopilot()` of a process blocks for seconds** while Traffic
  Manager builds its map. A position read before it and compared after it
  includes that time: a Mass car at `47 km/h` read as a `19.6 m` handover jump.
  Create Traffic Manager first (`client.get_trafficmanager()`).
- **Traffic survival over a short run** — a vehicle dies only when its path
  reaches a dead end, so a short `carla_validate_xodr.py` run (7.5 s by
  default) passed a network in which no junction could be entered. Read its `junction entries`
  and `route reach` lines, not just who is alive.

## Traps that have already been paid for

Each of these produced a wrong diagnosis before the real cause was found. They
are in the code comments too; this is the index.

- **`-ExecCmds` splits on commas and runs AFTER `BeginPlay`.** Joining commands with `|` passes the entire string as one command, sets the first CVar from a trailing argument whose `atoi` is `1`, and drops the remaining commands silently. In addition, CVars read once inside `AMassSpawner::BeginPlay` (such as `ai.mass.scalability.SpawnDensityMultiplier`) latch before `-ExecCmds` executes on Frame 1; pass those via `Run-CarlaCity.ps1 -StartupCVars` (`-ini:Engine:[ConsoleVariables]:...`) or use `carla.MassBridge.CrowdDensityScale` to despawn and respawn `MassCrowd` spawners at runtime.
- **Never cache "already done" against a raw pointer.** World Partition unloads
  and reloads containers, and the allocator reuses addresses. A `TSet` of raw
  component or container pointers reports new, untagged geometry as finished.
  `CarlaFastGeoTagger` only caches registered containers and static mesh labels
  by `FObjectKey` (`ObjectIndex + SerialNumber`), which a reused address cannot
  match.
- **`MarkRenderStateDirty(true)` on a FastGeo component crashes the server.** It
  queues a component whose `ProxyState` is `Creating` for recreation and trips an
  assertion. It is also unnecessary. Do not "fix" its absence.
- **Native stderr redirection is terminating under `$ErrorActionPreference =
  'Stop'`.** `& git ... 2>$null` in PowerShell 5.1 wraps stderr in an
  ErrorRecord and kills the script before `$LASTEXITCODE` is read. Wrap native
  calls in a temporary `'Continue'`.
- **Capture world settings BEFORE mutating them.** `settings` is one mutable
  object; reading `synchronous_mode` back after writing it returns what you just
  wrote, and the "restore" then re-asserts the state it was meant to undo.
- **Walker AI is simulated in the CLIENT.** Detour steps inside
  `world.tick()` / `world.wait_for_tick()` and nowhere else. A script that
  `sleep`s sees every walker spawn and then stand still — indistinguishable from
  a broken navmesh.
- **A junction id must never equal a road id.** CARLA's `RoadParser` keeps a
  link's `elementId`, drops its `elementType`, and then treats the link as a
  junction only if no ROAD has that id. Junctions numbered 0..171 beside roads
  0..3336 made every junction approach a dead end, and the traffic manager
  silently destroys any vehicle whose path reaches one (`osm_mode` defaults to
  on). That looked like "`set_autopilot(True)` destroys the vehicle" and was
  reported upstream as a CARLA bug (issue 9) before the cause was found.
  `roadnetwork_to_xodr.py --selftest` now checks it.
- **`git diff HEAD` leaves new files out of the patch.** A file added to the
  CARLA checkout is untracked, so the regenerated patch lacks it and still
  applies. Run `git add -N <file>` on every new file before
  `git diff HEAD --output=...`.
- **Traffic Manager runs in the client.** A fix under
  `LibCarla/source/carla/trafficmanager/` reaches a test only through a rebuilt
  and reinstalled wheel (`cmake --build Build --target carla-python-api`, then
  `pip install --force-reinstall --no-deps <wheel>`). The server build does not
  contain it.
- **`carla_validate_xodr.py` without `--offline` replaces the loaded world**
  through `generate_opendrive_world()`. Run it last, or pass `--offline`.
- **A 2D road-surface test counts a viaduct as road.** `add_signals_to_xodr.py`
  pushed `214` Big City signal poles more than 12 m from their road, and `64`
  stop lines up to `24 m` back, because a freeway above covered the kerb. CARLA's
  `Map.get_waypoint(project_to_road=False)` has the same flaw: it picks the
  nearest lane in 3D and tests containment in 2D, so a pole under a viaduct
  reads as inside a lane.
- **MassTraffic's Overseer never moves City Sample vehicles.** Its query requires
  `FMassTrafficVehicleDamageFragment`, which City Sample's vehicles lack. Recycled
  vehicles stood on their lanes, invisible and stopped, and Mode 1 traffic
  stalled within minutes. `v1.5.0` recorded the stall without a cause, and `51`
  of `63` queue leaders facing a red light pointed at the light code.
  `CarlaMassRecycle` moves them (`carla.MassBridge.RelocateRecycled`).
- **A function-local `static TAutoConsoleVariable` registers when its function
  first runs.** `carla.Streaming.HeroRadiusCm` and the spawn-wait variables
  lived inside `UCarlaEpisode::SpawnActorWithInfo`, so `-ExecCmds` and console
  settings made before the first spawn were rejected, and that spawn used the
  defaults. Declare console variables at file scope.
- **UBT does not relink the `Carla` module when `carla-server.lib` changes.**
  A rebuilt `Build/LibCarla` library left `UnrealEditor-Carla.dll` linked
  against the old one, and a server-side LibCarla fix seemed to have no effect.
  Delete `<CitySample>/Plugins/Carla/Binaries/Win64/UnrealEditor-Carla.dll`
  (or run a full integrate) after rebuilding `carla-server`.
- **A client caches each actor's description by id.** A handover replaces a
  Mass proxy by a stock actor with the same id, so the client that held the
  proxy keeps reporting `vehicle.mass.*` and its attributes. That looked like a
  failed handover. Read `type_id` and `role_name` through a new `carla.Client`.
- **At a STOP sign, `get_traffic_light()` returns a `carla.TrafficSign`.**
  It is `UCarlaStopSignSubsystem`'s hidden helper (`z = -500 m`) and has no
  `state`. Test `isinstance(light, carla.TrafficLight)` before reading it.
- **A connection to port `2002` switches the server to synchronous mode.** Any
  TCP connection to the secondary-server port counts as a secondary server:
  `OnPreTick` then switches the primary to synchronous mode at `20 Hz`
  (`CarlaEngine.cpp:946-954`), which outlasts the connection, and a client
  that only calls `wait_for_tick()` times out. The next frame also reads the timings of every
  actor registered as a traffic light (ISSUES-TO-FILE.md Issue 16). Two servers
  crashed on a light without controller after connections whose sender was
  never identified, and the timeout looked like a hung server.
- **`FActorRegistry::Register()` can free the entry you hold.** The patch makes
  `Register(Actor, Desc, DormantId)` replace an actorless dormant entry when the
  actor has the entry's kind (the handover), which deletes the old
  `FCarlaActor`. Look the entry up again by id after `Register()`. An actor of
  another kind binds to the entry and keeps its type: the STOP helper stays a
  `TrafficSign`, and a pedestrian stand-in stays a `Walker` until
  `UnbindActor()` detaches it. A first version replaced every dormant entry, so
  the STOP helper became a traffic light without controller and Issue 16
  crashed the server. Test `IsDormant()` before treating an entry with an actor
  as handed over: the bridge stopped mirroring every proxy with an actor bound,
  so each pedestrian a CARLA car hit got a new proxy id, and the old proxy stayed
  frozen at the contact point.
- **UE 5.8's Mass processing queue breaks processor order within a frame.** With
  `mass.UseProcessingQueue 1` (the engine default), MassTraffic's vehicle control
  moved far vehicles in frames in which processors declared directly before and
  after it read their chunks as not ticking (`1,289-1,843` moves over `5 m` per
  `10 s` on `Small_City_LVL`, `0` with the queue off). The far proxies seemed to
  jump without a cause, and a correction placed before vehicle control changed
  other vehicles than the ones it moved. `CarlaMassBridgeModule.cpp` turns the
  queue off at startup. Its configuration is built when a world's Mass phases
  start, so switch it only at startup
  (`Run-CarlaCity.ps1 -StartupCVars "mass.UseProcessingQueue=1"`).
- **A server log that grows by hundreds of megabytes points at a recycled vehicle
  missing from its lane's links.** MassTraffic's Overseer then retries the
  vehicle every frame and logs two `LogMassTraffic` errors per lane: one
  `Small_City_LVL` server wrote `418 MB` in `23 min` after the handover checks.
  `CarlaMassRecycle` relocates such vehicles now. Reproduce the state with
  `carla.MassBridge.TestDropFromLaneLinks <metres>`, or run
  `tools/carla_mass_relink.py`, which also checks the relocation.
- **UE 5.8's `[GlobalIlluminationQuality@*]` overwrites `r.DistanceFieldAO=0`
  from `[ShadowQuality@*]`.** CARLA `1.0`'s `DefaultScalability.ini` sets
  `r.DistanceFieldAO=0` in `[ShadowQuality@0..3]`, and UE 5.8's
  `BaseScalability.ini` sets `r.DistanceFieldAO=1` later in
  `[GlobalIlluminationQuality@1..Cine]` ([carla#10487](https://github.com/carla-simulator/carla/issues/10487)). With
  `r.DistanceFields.SupportEvenIfHardwareRayTracingSupported=1`, legacy DFAO
  crushes road pixels under low-clearance static-mesh `MeshSDF` vehicles to
  `(0, 0, 0)` pitch black and smears `1.5-2.5 m` black trails behind moving Mass
  traffic while leaving skinned `USkeletalMeshComponent` vehicles untouched. Keep
  `r.DistanceFieldAO=0` in `[GlobalIlluminationQuality@0..Cine]`,
  `DefaultEngine.ini` `[SystemSettings]`, and `CarlaMassBridgeModule.cpp`.
- **ZoneGraph runtime repairs must run before `MassTraffic` and `MassCrowd`
  without re-registering `AZoneGraphData`.** Calling `UnregisterZoneGraphData`
  and `RegisterZoneGraphData` bumps `FZoneGraphDataHandle::Generation` and trips
  `ZoneGraphAnnotationSubsystem.h:37` against queued initial crowd-lane events.
  Instead, call `Collection.InitializeDependency<UMassCrowdSubsystem>()` and
  `<UMassTrafficSubsystem>()` before binding `OnPostZoneGraphDataAdded`; UE's
  `TMulticastDelegate::Broadcast` invokes listeners in reverse (LIFO) order, so
  binding last runs repairs first (`crowdBuilt=0 trafficBuilt=0`). Read CVars
  with `GetValueOnAnyThread()` in worker-thread Mass processors.

## Rules

1. **Never commit City Sample-derived data.** No `zonegraph*.json`,
   `roadnetwork*.json`, `lights*.json`, `*.xodr`, `*.obj`, `*.bin`. They are
   Epic's content once derived. `.gitignore` covers them; check `git status`
   before committing anyway. The one deliberate exception is
   `docs/citysample-carla.{mp4,gif}`, which the owner chose to include.
2. **Regenerate `patches/carla-1.0-citysample.patch` with
   `git diff HEAD --output=...`** from the CARLA `1.0` (`3ea166118d2c`) checkout
   (never use PowerShell `>` redirection, which writes UTF-16LE BOM), and verify
   with `git apply --reverse --check`. `.gitattributes` marks `*.patch` `-text`
   so git never rewrites its line endings.
3. **Keep the vendored plugin in sync.** After editing
   `plugins/CarlaMassBridge/`, the project copy is downstream. `diff -r` them if
   a change seems not to take effect.
4. **Do not widen a claim past its measurement.** "0.4 % unlabeled" is a number
   from one viewpoint at one moment. Say which, or say "about".
5. **Report failures as failures.** The README's value is that its numbers are
   real. If a check fails, say so with the output.

## Where things are

```
tools/                     Python converters and CARLA client checks; PowerShell drivers
plugins/CarlaMassBridge/   traffic-light & STOP sync, Mass->CARLA bridge/safety/collision/parked cars, streaming anchors, HDR mirrors, and FastGeo tagger
CityRoadExport/            UE plugin, -run=ExportZoneGraph
patches/                   CARLA 1.0 patch (carla-1.0-citysample.patch) + legacy 0.10 patch
config/                    [CarlaTagger] label rules, appended to the project's DefaultGame.ini
docs/                      KNOWN-LIMITATIONS.md, IMPLEMENTATION-PLAN.md, showcase videos
ISSUES-TO-FILE.md          18 CARLA issues, 14 filed upstream (#9869 corrected), 3 PRs for 14 and 18
```

Read `README.md` §8 and `docs/KNOWN-LIMITATIONS.md` for remaining caveats before
assuming you found something new.

<!-- agent-standards:defects:start -->
## Report and fix defects that you encounter

Prepare a fix for every defect that you encounter while working in this repository, including defects outside the current task. Keep each fix on its own branch.

1. Reproduce the defect with a minimal example: the input, the command, the versions, the observed result, and the expected result.
2. Search the open and closed issues and pull requests. Use the existing issue if there is one.
3. Otherwise, create an issue first. Include the reproducible example.
4. Then create a pull request that links the issue. Include the reproducible example as a test that fails without the fix. If the repository has no tests, give the commands and both results in the description. This section is the maintainer's request for such pull requests.

Do the same for a defect in an upstream package that you encounter while using this repository, if the policy of that project allows contributions from agents. Read its contribution guidelines first, follow its process, and respect its limits. If the policy does not allow them or does not mention them, give the reproducible example and the proposed fix to the person you work for.

Report security vulnerabilities privately. Keep participant data and content from private repositories out of public issues and pull requests.
<!-- agent-standards:defects:end -->
