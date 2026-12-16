# City Sample to CARLA

Run Epic Games' **City Sample** (Unreal Engine 5.8) as a **CARLA 1.0** simulator with native city geometry, synchronised traffic lights, CARLA traffic, and CARLA sensors, or extract its road network as standalone ASAM OpenDRIVE.

[![CI](https://github.com/M-Colley/citysample-carla/actions/workflows/ci.yml/badge.svg)](https://github.com/M-Colley/citysample-carla/actions/workflows/ci.yml)
[![DOI](https://zenodo.org/badge/DOI/10.5281/zenodo.22306770.svg)](https://doi.org/10.5281/zenodo.22306770)
[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)

![CARLA driving through the City Sample, four sensors at once](docs/citysample-carla.gif)

*Four synchronised CARLA 1.0 sensors on Epic's City Sample (`Big_City_LVL`): RGB, semantic segmentation, depth, and top-down LiDAR. Above: 5.5× time-lapse GIF (`9.05 MB`); full real-time 3-minute MP4 (`9.08 MB`): [docs/citysample-carla.mp4](docs/citysample-carla.mp4).*

---

## Two Ways to Use This Repo

You can stop after Part A if you only need the road network, or continue through Part B to serve the full Unreal city in CARLA 1.0:

| Workflow | What you get | Requirements |
|---|---|---|
| **[Part A — Road network](#2-part-a--extract-the-road-network)** | `Small_City_LVL` and `Big_City_LVL` exported as ASAM **OpenDRIVE** (`.xodr`) with signals, signs, speed limits, and crosswalks. Runs in any CARLA (`generate_opendrive_world`). | Stock UE 5.8 + City Sample + Python 3.10+ |
| **[Part B — Full city server](#3-part-b--run-city-sample-as-a-carla-10-server)** | CARLA 1.0 serving the City Sample levels directly — Nanite/Lumen buildings, props, Mass traffic & crowd, pedestrian navmeshes, and full sensor suite. | Also needs CARLA 1.0 + CARLA's UE 5.8 fork built from source (~385 GB disk, 64 GB RAM) |

### Supported Maps (CARLA 1.0, `v1.6.3`)

| Map | Footprint | Roads & Junctions | Signals & Curbside Signs | Pedestrian NavMesh |
|---|---|---|---|---|
| **`Small_City_LVL`** | `1.66 × 1.30 km` (`145 km` lanes) | `2,940` roads (`283` multi-lane) · `185` junctions (`4,724` spawns) | `355` synced lights · `199` stop · `197` speed (`30-80 km/h`) · `1,096` crosswalks | `620` tiles (`4.8 MB`) from `7,846` ZoneGraph pedestrian lanes |
| **`Big_City_LVL`** | `4.16 × 4.99 km` (`1,199.3 km` lanes) | `21,497` roads (`1,601` multi-lane) · `1,359` junctions (`34,144` spawns) | `2,176` synced lights · `2,130` stop · `24` yield · `1,312` speed (`30-80 km/h`) · `8,310` crosswalks | `5,591` tiles (`39.6 MB`) from `59,384` ZoneGraph pedestrian lanes |

> ### Quick Notes Before Collecting Data
>
> - **Works out of the box**: Properly exposed RGB cameras (CARLA's competing fallback sky is suppressed automatically on pre-lit levels), **real-time HDR rear-view and wing mirrors** across CARLA vehicles, depth, GNSS, IMU, collision sensors, vehicle control, mid-block lane changes across multi-lane carriageways, **synchronised MassTraffic and CARLA traffic lights** (`355/355` and `2,175/2,176` lights bound, `0` red-light violations in light or heavy traffic), **camera semantic segmentation** (`0.0 %` and `0.4-0.5 %` settled `Unlabeled`, `0.00 %` out-of-range labels from Run 1, including Mass vehicles and pedestrians), **semantic & plain LiDAR** (`1.26 %-1.96 %` unlabeled, `0` ego self-hits), **radar**, `ground_projection` and `cast_ray` anywhere on the map (the cells along the ray stream in first), stop/yield/speed-limit signs (`0` poles inside a driving lane at their own level), and exact crosswalks (`0.00 m` offset). (`carla.MassBridge.SyncTrafficLights`, `carla.MassBridge.ActuateSignalisedIntersections`, `carla.FastGeoTagger.Enable`, `carla.Mirrors.Enable`, and `carla.MassBridge.RightOfWay` all default to `1`.)
> - **Two opt-in additions**:
>   - Pass `-ExecCmds "carla.MassBridge.Enable 1"` to mirror Epic's ambient **Mass traffic and crowd** (every vehicle and pedestrian) into `world.get_actors()` with **two-way yielding** alongside CARLA's Traffic Manager. The first `apply_control()`, `set_autopilot()` or similar call on a proxy hands it over to a stock CARLA actor with the same id, and `destroy()` removes it. Pass `"carla.MassBridge.DisableMassTraffic 1"` for pure CARLA traffic (overhead signals automatically switch to `CARLA -> Mass` sync; §3 Step 6).
>   - Build & install the **Recast navmesh** (`Content\Map\Nav\<Map>.bin` or `Saved\Nav\<Map>.bin`) to enable CARLA walkers and `get_random_location_from_navigation()` (§3 Step 3).
> - **Caveats**: `spawn_actor()` waits for the cells within `150 m` of a new `hero`; farther cells take 20 to 25 s to stream in. Speed and yield signs are derived from ZoneGraph road classes, and the speed plates show the nearest mph value. Beyond `500 m` from every CARLA actor and the spectator, MassTraffic updates a vehicle about once per second, so its proxy moves in steps. One server session in `24` crashed in `D3D12RHI` ray tracing. See **[Known Limitations](#8-known-limitations)** and **[docs/KNOWN-LIMITATIONS.md](docs/KNOWN-LIMITATIONS.md)**.

---

## 1. Prerequisites

| Requirement | Part A | Part B |
|---|:--:|:--:|
| **City Sample** (free on Fab → add to library → create project) | ● | ● |
| **Visual Studio 2022** (or Build Tools) with **C++ x64** + **.NET Framework 4.8 SDK** (`tools/Install-NetFxSdk.ps1`) | ● | ● |
| **Python 3.10+** | ● | ● |
| **Unreal Engine 5.8** (Epic Games Launcher) | ● | |
| **CARLA Python package** (`pip install carla`, optional — only to test `.xodr` in stock CARLA) | ● | |
| **CARLA 1.0 built from source** + **CARLA's UE 5.8 fork** (requires an Epic-linked GitHub account) | | ● |
| ~**385 GB** free disk & ~**64 GB** RAM | | ● |

Run the prerequisite checker before starting:

```bash
python tools/doctor.py            # checks full Part B requirements
python tools/doctor.py --part-a   # checks Part A only
```

---

## 2. Part A — Extract the Road Network

### Step 1 — Build the ZoneGraph export plugin (once)

Copy `CityRoadExport/` into `<CitySample>/Plugins/CityRoadExport/`, then build the editor target:

```bash
"C:\Program Files\Epic Games\UE_5.8\Engine\Build\BatchFiles\Build.bat" CitySampleEditor Win64 DebugGame -Project="<CitySample>\CitySample.uproject"
```

### Step 2 — Export Epic's ZoneGraph

```bash
"C:\Program Files\Epic Games\UE_5.8\Engine\Binaries\Win64\UnrealEditor-Win64-DebugGame-Cmd.exe" "<CitySample>\CitySample.uproject" -run=ExportZoneGraph -Map=/Game/Map/Small_City_LVL -Out="C:\full\path\to\zonegraph.json" -unattended -nosound -nullrhi
```

- Always pass an **absolute path** to `-Out=` (Unreal sets its working directory to `Engine\Binaries\Win64`).
- Pass `-Map=/Game/Map/Big_City_LVL` to export Big City instead (`91,288` lanes, ~362 MB JSON vs. ~50 MB for Small City).

### Step 3 — Convert to OpenDRIVE and add signals & signs

```bash
# 1. Lanes -> road network -> OpenDRIVE 1.4 (with road-class speed limits & crosswalks)
python tools/zonegraph_to_roadnetwork.py zonegraph.json -o roadnetwork.json
python tools/roadnetwork_to_xodr.py roadnetwork.json -o SmallCity.xodr

# 2. Extract Epic's authored traffic lights and add stop, yield & US MUTCD speed-limit signs
python tools/masstraffic_lights_to_json.py "<CitySample>/Content/AI/Traffic/TrafficLights/CitySampleSmallCityTrafficLights.uasset" -o lights.json
python tools/add_signals_to_xodr.py SmallCity.xodr lights.json -o SmallCity-signals.xodr
```

*(For `Big_City_LVL`, pass `CitySampleBigCityTrafficLights.uasset` and write `BigCity-signals.xodr`.)*

### Step 4 — Plot or drive in any CARLA

```bash
python tools/plot_xodr.py SmallCity-signals.xodr -o SmallCity.png   # offline PNG plot
python tools/carla_validate_xodr.py SmallCity-signals.xodr          # test routing on a running CARLA server
```

---

## 3. Part B — Run City Sample as a CARLA 1.0 Server

Build against the pinned **CARLA 1.0** release revisions:
- **CARLA source**: tag [`1.0`](https://github.com/carla-simulator/carla/releases/tag/1.0) (`3ea166118d2c`)
- **CARLA UE 5.8 fork**: tag `1.0` (`b76fce0e3bcb`) — build per CARLA's [Windows UE5 build guide](https://github.com/carla-simulator/carla/blob/1.0/Docs/build_windows_ue5.md)
- **CARLA content**: commit [`55228c1ccca1`](https://bitbucket.org/carla-simulator/carla-content/commits/55228c1ccca1b698e5ad8c638c576d523bcdebb9)

Set these environment variables once per PowerShell session so every script finds your trees automatically:

```powershell
$env:CARLA_DIR      = "C:\carla-ue58\carla"                                     # CARLA 1.0 source checkout
$env:CARLA_UE_DIR   = "C:\carla-ue58\UnrealEngine5_carla"                       # Built CARLA fork of UE 5.8
$env:CITYSAMPLE_DIR = "$env:USERPROFILE\Documents\Unreal Projects\CitySample"   # City Sample project
```

### Step 1 — Fetch minimal CARLA content (skips 91% of unused town assets)

Run from **Git Bash**:

```bash
bash tools/fetch-carla-content.sh
```

Checks out the required CARLA blueprints, materials, props, and vehicle/walker assets (~46 GiB working tree instead of the full 513k-file LFS repository; set `LFS_CACHE` to place Git LFS cache on another drive).

### Step 2 — Build CARLA C++ and the Python wheel

Run from **this repository**:

```bash
SetupWithBuildTools.bat --skip-content
```

Applies `patches/carla-1.0-citysample.patch` to `%CARLA_DIR%` and builds LibCarla (`carla-server.lib` + `carla-client.lib`), `RecastBuilder.exe`, the Unreal plugin configuration, and the CARLA 1.0 Python wheel under `%CARLA_DIR%\Build\PythonAPI\dist\` (works with either VS 2022 Build Tools or the full IDE). Install the built `.whl` into your Python virtual environment. *(Whenever a future `git pull` updates `LibCarla/` hunks in `patches/carla-1.0-citysample.patch`, re-run `SetupWithBuildTools.bat --skip-content` and reinstall the wheel before `Build-CarlaCity.ps1`; `Integrate-CarlaIntoCitySample.ps1` warns automatically when `carla-server.lib` is older than `LibCarla/source`.)*

### Step 3 — Build the pedestrian navmesh (recommended)

Mesh Epic's measured ZoneGraph pedestrian lanes (`--zonegraph`) together with the OpenDRIVE roads and crosswalks, then build the Recast `.bin`:

```bash
python tools/xodr_to_recast_obj.py SmallCity-signals.xodr --zonegraph zonegraph.json -o SmallCity.obj
"%CARLA_DIR%\Build\_deps\recastnavigation-build\RecastBuilder\RecastBuilder.exe" SmallCity.obj 0.3
```

*(Repeat with `BigCity-signals.xodr` and Big City's `zonegraph.json` -> `BigCity.obj` -> `BigCity.bin` if using `Big_City_LVL`.)*

### Step 4 — Integrate CARLA into the City Sample project

Close Unreal Editor if running, then run:

```powershell
powershell -File tools\Integrate-CarlaIntoCitySample.ps1
```

This applies `patches/carla-1.0-citysample.patch` to `$CARLA_DIR`, copies the CARLA plugins and `plugins/CarlaMassBridge` into the City Sample project, junctions `Content/Carla`, configures collision channels and tagger rules, and installs `SmallCity-signals.xodr` / `SmallCity.bin` (and `BigCity-signals.xodr` / `BigCity.bin` when present in the repo root or passed via `-BigCityOpenDrive` / `-BigCityNavMesh`).

- Dry-run check without modifying files: `-CheckOnly`
- Revert the City Sample project to its backed-up state: `-Undo` (add `-RevertCarlaPatch` to also unpatch `$CARLA_DIR`, and `-RemoveEngineRegistration` to remove the `HKCU` Unreal Engine entry)

#### Apply local lane corrections (optional per-lane JSON overrides)

Since `v1.6.3`, `zonegraph_to_roadnetwork.py`, `xodr_to_recast_obj.py`, and `UCarlaZoneGraphGeometrySubsystem` repair divided-road median turning lanes (`FixMedianTurns=1`, `TightenTurnSteering=1`) and street-level freeway ramp crosswalks (`FixRampCrosswalks=1`, `UnstuckCrowdPedestrians=1`) automatically across the entire city with no manual Unreal survey step. The optional per-lane JSON override workflow below remains available when you want custom surveyed overrides on specific lanes (pass `--lane-corrections` to `zonegraph_to_roadnetwork.py`, and `-ZoneGraphOverrides` / `-BigCityZoneGraphOverrides` to `Integrate-CarlaIntoCitySample.ps1`).

To generate a median clearance correction, survey the obstacle footprint in Unreal coordinates and save it as a WKT polygon. Run `tools/zonegraph_median_clearance.py` with the local ZoneGraph export, the polygon, the road elevation, and the required vehicle clearance. The generator uses Shapely and reports any intersecting lane that it cannot clear within the requested shift. Keep the footprint and the correction JSON with the local City Sample files.

#### Repair the reported Small City paths

The Small City correction uses the collision geometry in your City Sample installation. Export `SmallCity-zonegraph.json` as described in Part A. Then survey the median and ramp with the Unreal editor commandlet.

```powershell
$env:CITYSAMPLE_SURVEY_OUTPUT = Join-Path (Get-Location) 'logs\small-city-geometry'
$editor = Join-Path $env:CARLA_UE_DIR 'Engine\Binaries\Win64\UnrealEditor-Cmd.exe'
$project = Join-Path $env:CITYSAMPLE_DIR 'CitySample.uproject'
$survey = (Resolve-Path tools/survey_smallcity_geometry.py).Path
& $editor $project -run=pythonscript "-Script=$survey" -nullrhi -unattended -Multiprocess
```

The commandlet writes both surveys to `CITYSAMPLE_SURVEY_OUTPUT`. Keep the survey and generated corrections with the local City Sample files.

```powershell
python -m pip install networkx shapely
$samples = $env:CITYSAMPLE_SURVEY_OUTPUT
python tools/zonegraph_median_clearance.py SmallCity-zonegraph.json --survey "$samples/issue23-collision-survey.json" -o "$samples/median-zonegraph-overrides.json"
python tools/zonegraph_crosswalk_clearance.py SmallCity-zonegraph.json "$samples/issue24-collision-survey.json" --merge "$samples/median-zonegraph-overrides.json" -o "$samples/SmallCity-zonegraph-overrides.json"
python tools/zonegraph_to_roadnetwork.py SmallCity-zonegraph.json --lane-corrections "$samples/SmallCity-zonegraph-overrides.json" -o "$samples/SmallCity-roadnetwork.json"
python tools/roadnetwork_to_xodr.py "$samples/SmallCity-roadnetwork.json" -o "$samples/SmallCity.xodr"
python tools/add_signals_to_xodr.py "$samples/SmallCity.xodr" lights.json -o "$samples/SmallCity-signals.xodr"
powershell -File tools/Integrate-CarlaIntoCitySample.ps1 -OpenDrive "$samples/SmallCity-signals.xodr" -ZoneGraphOverrides "$samples/SmallCity-zonegraph-overrides.json"
powershell -File tools/Build-CarlaCity.ps1
```

Use the Small City `lights.json` from Part A. On startup, the server reports the number of corrected lanes. CARLA uses the corrected turn geometry from OpenDRIVE. Mass pedestrians use the corrected ramp paths from the JSON file.

### Step 5 — Build and launch the server

```powershell
powershell -File tools\Build-CarlaCity.ps1
powershell -File tools\Run-CarlaCity.ps1                     # Small_City_LVL (default)
powershell -File tools\Run-CarlaCity.ps1 -Map Big_City_LVL   # Big_City_LVL
```

> **First launch note:** A cold Derived Data Cache takes **1–2 hours** while Unreal compiles City Sample's Nanite meshes, shaders, and 8K textures (~75 GB of DDC/Intermediate output). Warm launches take **~60–80 s** on `Small_City_LVL` and **~3–5 min** to first tick on `Big_City_LVL`.

### Step 6 — Verify and configure runtime options

```bash
python tools/carla_probe.py --shots 4 --traffic 60         # map topology, RGB shots, Traffic Manager survival
python tools/verify_sensors.py                             # semantic & plain LiDAR, radar, raytracer, segmentation
python tools/carla_traffic_lights.py --watch 32 --verify-sync  # signal sync, exposure, 0 red-light violations
python tools/segmentation_census.py --settle 25            # semantic segmentation census (settles at 0.0%-0.4% Unlabeled)
python tools/carla_mass_bridge.py --test-yielding          # Mass ECS proxies + two-way Mass <-> CARLA braking
python tools/carla_mass_bridge.py --test-control           # destroy() and control handover of Mass proxies
python tools/carla_mass_bridge.py --test-collision         # collision events name the Mass pedestrian's proxy
python tools/carla_mass_relink.py --drops 6                # recycled vehicles missing from their lane's links are relocated
python tools/carla_traffic_lights.py --traffic 60          # Traffic Manager cars at red lights and STOP signs
python tools/carla_mass_flow.py --cycles 7                 # does MassTraffic keep moving, do the lights cycle (one line per ~70 s)
python tools/carla_junction_safety.py --scenario all       # SyncTrafficLights 2 junctions: contacts, left turns, crosswalk clearance (pip install numpy shapely)
python tools/carla_tm_scenarios.py --scenario straddle     # Traffic Manager K-turns and lane straddlers; tests the wheel it runs with (also stuck-timer, reverse-space)
python tools/carla_walkers.py --walkers 30                 # navmesh spawning & pedestrian movement
python tools/carla_sign_census.py                          # sign actors against the OpenDRIVE signals (speed-limit type ids)
python tools/carla_ray_stream.py --distance 700            # cast_ray() far from every streaming source, RayAutoStream 0 and 1
python tools/carla_tick_rate.py "all|" "capped|carla.MassBridge.MaxProxies 150;carla.MassBridge.MaxWalkers 100"   # server tick rate per condition
python tools/carla_console.py "carla.MassBridge.SyncTrafficLights 2"   # run console commands on the running server
```

Useful server flags (`Run-CarlaCity.ps1`):

| Option / CVar | Default | Purpose |
|---|---|---|
| `-Map Big_City_LVL` | `Small_City_LVL` | Serve the full `4.16 × 4.99 km` city instead of Small City |
| `-Quality Medium` (or `Low`) | `Epic` | Lower UE5 scalability to raise FPS with multi-camera rigs |
| `-RenderOffScreen` | off | Headless off-screen rendering |
| `carla.MassBridge.SyncTrafficLights` | `1` | Synchronise MassTraffic, MassCrowd crosswalks, and CARLA signals (`1`: Mass -> CARLA with pure-CARLA fallback; `2`: CARLA -> Mass; `0`: off) |
| `carla.MassBridge.CrosswalkWalkSpeed` | `1.2` | Mode `2`: open a `MassCrowd` crosswalk only while its crossing approaches stay red for at least `length / speed + CrosswalkClearanceMargin` seconds (`0` restores the `v1.4.0` rule) |
| `carla.MassBridge.CrosswalkClearanceMargin` | `1.0` | Seconds added to that crossing time |
| `carla.MassBridge.CrosswalkMinGreen` | `1` | Mode `2`: lengthen CARLA light phases until every bound crosswalk gets that red window once per cycle (`0` keeps CARLA's light times) |
| `carla.MassBridge.ActuateSignalisedIntersections` | `1` | Keep signalised Mass phases actuated before `EndPhysics` so light traffic never skips `3 s` Yellow intervals |
| `carla.MassBridge.HideDuplicateCarlaTrafficLights` | `0` | Hide CARLA's spawned kerbside pole meshes when bound to an authored overhead Mass light (keeps trigger boxes) |
| `carla.MassBridge.EnforceStopSigns` | `1` | Enforce mandatory stop-and-yield behaviour across OpenDRIVE `<signal type="206">` signs and streamed `FastGeo` `SM_StopSign_A` props |
| `carla.MassBridge.HideDuplicateCarlaStopSigns` | `1` | Hide CARLA's OpenDRIVE-spawned `BP_Stop01` meshes and mesh collision while keeping `traffic.stop` actors, landmarks, and trigger boxes alongside City Sample's native `SM_StopSign_A` props (`0`: show all; `1`: hide all OpenDRIVE `BP_Stop01` meshes; `2`: hide only poles within `5 m` / `2 m` Z of a streamed `SM_StopSign_A`) |
| `carla.MassBridge.FixRampCrosswalks` | `1` | Shift ZoneGraph crosswalk lanes across street-level freeway ramps and linked corner lane endpoints forward into the painted yellow crosswalk at map load so `MassCrowd` pedestrians clear concrete ramp barriers (`0` keeps raw ZoneGraph) |
| `carla.MassBridge.FixMedianTurns` | `1` | Reshape ZoneGraph turning lanes beside divided-road raised medians at map load with a straight lead-in and lead-out clearing the `+4.5 m` median nose before curving (`0` keeps raw ZoneGraph) |
| `carla.MassBridge.TightenTurnSteering` | `1` | Apply Ackermann pure-pursuit steering (`3.2-5.2 m` lookahead) to physics-driven `MassTraffic` vehicles approaching or traversing turning intersection lanes instead of City Sample's `1.5 s` lookahead (`0` uses default PID steering) |
| `carla.MassBridge.UnstuckCrowdPedestrians` | `1` | Guide High-LOD `MassCrowd` character actors around static world obstacles via lateral capsule sweeps when `MoveTarget` stalls behind a barrier (`0` off) |
| `-ExecCmds "carla.MassBridge.Enable 1"` | `0` | Mirror Epic's Mass vehicles and trailers (per-mesh 3D boxes, `Car`/`Truck`/`Bus` classes) and `MassCrowd` pedestrians into `world.get_actors()` |
| `carla.MassBridge.MaxProxies` / `MaxWalkers` | `-1` | Cap the mirrored Mass vehicles / pedestrians, nearest `hero` first (`-1`: all, `0`: none) |
| `carla.MassBridge.ProxyControl` | `2` | `0`: read-only proxies; `1`: `destroy()` recycles the Mass vehicle or removes the pedestrian; `2`: also replace a proxy by a stock CARLA vehicle or walker with the same actor id and `role_name="mass_handover"` on the first call that changes it (`apply_control()`, `set_autopilot()`, `set_target_velocity()`, ...) |
| `carla.MassBridge.FollowHero` | `1` | With a `MaxProxies` or `MaxWalkers` cap, mirror the proxies nearest `role_name="hero"` (falls back to the spectator) |
| `carla.MassBridge.TrafficSafety` | `1` | Recycle overlapping or unstoppably close Mass vehicles on CARLA spawn, cancel cut-ins, recycle stalled intersection cars, and run `RightOfWay` |
| `carla.MassBridge.RelocateRecycled` | `1` | Once a second, move MassTraffic vehicles that MassTraffic recycled to a free lane far from the observers. MassTraffic's Overseer never moves City Sample vehicles, so they stood invisible on their lanes and stopped Mode `1` traffic |
| `carla.MassBridge.RecycleHeldMidLane` | `0` | Recycle a MassTraffic vehicle that stood this many seconds mid-lane behind a vehicle on another lane, which it followed through a lane-change or merge reference (`0`: off) |
| `carla.MassBridge.IntersectionClearanceTimeout` | `8` | Seconds a signalised MassTraffic intersection waits after its period for the closing lanes and the current crosswalks to empty before the next period starts, also with pedestrians still crossing (`0`: wait without limit, as MassTraffic does) |
| `carla.MassBridge.VariableTickFix` | `2` | MassTraffic updates a vehicle about once per second beyond `500 m` from every viewer and sizes the step by the interval before the vehicle's previous update. `2` sets each step to the time since that update, `1` only logs the mismatch every `10 s`, `0` turns both off. Needs `mass.UseProcessingQueue 0` |
| `mass.UseProcessingQueue` | `0` (plugin) | UE 5.8's Mass processing queue ran MassTraffic's vehicle processors out of their declared order, so the plugin turns it off at startup. The engine reads it when a world's Mass phases start: set it with `-StartupCVars "mass.UseProcessingQueue=1"` |
| `carla.MassBridge.RightOfWay` | `1` | Make MassTraffic vehicles yield along their ZoneGraph path: follow and stop behind CARLA vehicles in it, yield to CARLA vehicles, CARLA walkers and `MassCrowd` pedestrians predicted to cross it, and give way to conflicting Mass vehicles at junctions (permissive left turns wait for oncoming traffic) |
| `carla.MassBridge.RightOfWayRadius` | `-1` | Metres around CARLA actors and the spectator inside which `RightOfWay` runs (`-1`: every MassTraffic vehicle under `SyncTrafficLights 2`, `250 m` otherwise; `0`: every vehicle) |
| `carla.MassBridge.StopAtCarlaStopLine` | `1` | Stop MassTraffic vehicles at the CARLA stop line of their lane on red. Mass lanes end up to `4 m` past it, where turning CARLA cars drive (`0`: stop where MassTraffic stops) |
| `carla.MassBridge.PassStandingCarlaSeconds` | `5` | Seconds a CARLA vehicle must stand in a MassTraffic vehicle's lane before that vehicle changes to a free same-direction lane and passes it (`0`: wait behind it) |
| `carla.MassBridge.RightOfWayDebug` | `0` | Every `10 s`, log yield counts, the processor's mean wall time per frame and the lane changes around standing CARLA vehicles (`1`); `2` also logs every change of a vehicle's yield reason |
| `carla.MassBridge.DumpTrafficStall [n]` | command | Log why stopped MassTraffic vehicles stand still, with up to `n` examples, and which lane or intersection counters disagree with the vehicles on the lanes |
| `carla.MassBridge.TestDropFromLaneLinks [m]` | command | Test: recycle one MassTraffic vehicle at least `m` metres (default `300`) from the observer and remove it from its lane's next-vehicle links. The recycled-vehicle sweep relocates it within `2 s` and logs it |
| `carla.MassBridge.ExportCarlaObstacles` | `0` | Also publish CARLA vehicles & walkers as `FMassTrafficObstacleTag` entities (`v1.4.0` default). MassTraffic tests these as circles along a straight ray, so a CARLA car in the next lane stopped Mass cars |
| `carla.MassBridge.ExposeParkedVehicles` | `1` | Publish all citywide `FMassTrafficParkedVehicleTag` vehicles into `world.get_environment_objects()` |
| `carla.MassBridge.PedestrianCollision` | `1` | Fire CARLA `sensor.other.collision` events (`walker.mass.citysample`, `Pedestrians` = `12`) when a CARLA vehicle contacts `MassCrowd` walkers |
| `carla.MassBridge.DisableMassTraffic` | `0` | Despawn ambient MassTraffic & parked vehicles from `-ExecCmds` (switches overhead lights to `CARLA -> Mass`) |
| `carla.MassBridge.DisableMassCrowd` | `0` | Despawn ambient MassCrowd pedestrians from `-ExecCmds` |
| `carla.MassBridge.CrowdDensityScale` | `-1` | Scale ambient MassCrowd pedestrian spawners from `-ExecCmds` or live (e.g. `0.05` for 5 % crowd, `0` to despawn, `-1` untouched) |
| `MassTraffic.NumTrafficVehiclesScale` | `1.0` | Scale ambient MassTraffic vehicle count from `-ExecCmds` (e.g. `0.2`) |
| `-StartupCVars "Key=Value"` | off | Apply `PreInit` CVars via `-ini:Engine:[ConsoleVariables]` before `BeginPlay` spawners run (e.g. `ai.mass.scalability.SpawnDensityMultiplier=0.05`) |
| `carla.FastGeoTagger.Enable` | `1` | Semantic segmentation & semantic LiDAR tagging for registered `FastGeoStreaming` geometry |
| `carla.Mirrors.Enable` | `1` | Attach real-time HDR rear-view & wing-mirror render targets to active CARLA vehicles (`MaxVehicles`, `ResolutionScale`, `Brightness`) |
| `carla.Weather.KeepFallbackSkyOnLitMaps` | `0` | Keep CARLA's `BP_Carla_Sky` even when the map already owns a directional sun light |
| `carla.Streaming.HeroRadiusCm` | engine default | Override the hero vehicle's World Partition streaming radius (or set `world_settings.tile_stream_distance` live from Python) |
| `carla.Streaming.HeroSpawnWaitRadiusCm` / `SpawnWaitRadiusCm` / `SpawnWaitSeconds` | `15000` / `5000` / `4` | `spawn_actor()` returns once the cells within this radius (cm) of a new `hero` or `ego_vehicle` / any other vehicle or walker are active, waiting at most `SpawnWaitSeconds` |
| `carla.Streaming.RayAutoStream` | `1` | Stream the cells along each `world.cast_ray()` and `ground_projection()` segment and wait for them before tracing (`RayStreamWaitSeconds 4`, `RayStreamRadiusCm 6400`, `RayStreamKeepSeconds 30`) |
| `role_name="streaming_anchor[:<m>]"` / `carla.Streaming.Pin` | `250 m` | Attach a World Partition streaming source to any CARLA actor (or pin `X_cm Y_cm Z_cm [Radius_cm]`) to stream distant cells for `world.cast_ray()` without moving `hero` or `spectator` |

*(Note: pass multiple `-ExecCmds` separated by commas in PowerShell, e.g. `-ExecCmds "carla.MassBridge.Enable 1","carla.Streaming.HeroRadiusCm 60000"`. `python tools/carla_console.py "<command>"` runs a console command on the running server.)*

---

## 4. NVIDIA NuRec Photorealism (CARLA 1.0)

CARLA 1.0 includes native support (`PythonAPI/examples/nvidia/nurec`) for **NVIDIA Omniverse NuRec** (`nvcr.io/nvidia/nre/nre-ga:26.04.01`), combining CARLA's OpenDRIVE road collision, Chaos vehicle physics, and Traffic Manager with 3D Gaussian Ray Tracing (`3dgut-nrend`) over gRPC.

![CARLA 1.0 + NVIDIA NuRec 3DGUT photorealistic multi-camera and neural LiDAR replay](docs/citysample-carla-nurec.gif)

*CARLA 1.0 driving a reconstructed urban corridor with NVIDIA NuRec (`NRE 26.04.01`, `3dgut-nrend`): synchronized `120°` f-theta neural cameras, a `PANDAR128` neural LiDAR bird's-eye view (`~459k` points/sweep), and CARLA 1.0's UE 5.8 closed-loop physics view — first on the nominal trajectory, then with a `+1.8 m` counterfactual lane shift and CARLA Traffic Manager-controlled 3DGS traffic. Full MP4 (`8.12 MB`): [docs/citysample-carla-nurec.mp4](docs/citysample-carla-nurec.mp4).*

To run against the CARLA 1.0 server and Python wheel built in §3:

```bash
# 1. Start the NRE 26.04.01 gRPC server (Linux or WSL2 with NVIDIA Container Toolkit)
docker run --rm --gpus all -p 46435:46435 -v /path/to/scenes:/scenes:ro \
  nvcr.io/nvidia/nre/nre-ga:26.04.01 serve-grpc \
  --artifact-glob /scenes/<scene>.usdz --port=46435 --host=0.0.0.0 --enable-editing-actors

# 2. Run CARLA's NuRec client against your running CARLA 1.0 server
python %CARLA_DIR%/PythonAPI/examples/nvidia/nurec/nurec_runner.py --port 2000 --nurec-port 46435 -u <scene>.usdz
```

---

## 5. Measured Validation (`v1.6.3` on CARLA 1.0)

All figures below were measured on the live CARLA `1.0` server (`3ea166118d2c` / UE 5.8 `b76fce0e3bcb`) with default `SyncTrafficLights=1`, default `EnforceStopSigns=1`, default `HideDuplicateCarlaStopSigns=1`, default ZoneGraph geometry repairs (`FixRampCrosswalks=1`, `FixMedianTurns=1`, `TightenTurnSteering=1`, `UnstuckCrowdPedestrians=1`), default `TrafficSafety=1`, default `ExposeParkedVehicles=1`, default `PedestrianCollision=1`, default `FastGeoTagger=1`, default `Mirrors=1`, default native-sun lighting, and `MassBridge` enabled with every Mass entity mirrored and Epic's Mass processing queue off (`mass.UseProcessingQueue 0`, the plugin default). The junction row and the Mode 2 figures use `SyncTrafficLights 2`. Figures from earlier releases carry their version:

| Check | Tool | `Small_City_LVL` | `Big_City_LVL` |
|---|---|---|---|
| **Multi-Lane Routing & Crosswalks** | `carla_probe.py` / `carla_validate_xodr.py --offline` | `2,940` roads (`283` multi-lane · `29,358` lane-change wps) · `4,724` spawn points · `200/200` 500 m drives (`400/400` offline) · `1,096` crosswalks (`0.00 m` err, `v1.4.0`) · `0` dead ends | `21,497` roads (`1,601` multi-lane · `245,313` lane-change wps) · `34,144` spawn points · `200/200` 500 m drives · `8,310` crosswalks (`0.00 m` err, `v1.4.0`, `v1.6.0`) |
| **Traffic Light Sync (Modes 1 & 2)** | `carla_traffic_lights.py --verify-sync` | **`355/355` bound** (`106` groups, `694` crosswalk lanes) · **`0` red-light violations** in Mode 1 (`v1.6.0`) and Mode 2 (`371` red-light box ticks, `77` transitions in `35 s`) · RGB `mean=146.3/255` (`0.00 %` white-saturated) · Mode 2 `6/6` skewed arms + crosswalks synced (`v1.4.0`) | **`2,175/2,176` bound** (`619` groups) · **`0` red-light violations** · RGB `mean=68.9/255` (`0.00 %` white-saturated, `v1.6.0`) |
| **Mass Traffic Flow** | `carla_mass_flow.py` | Mode 1: `493-667` of `1,249` vehicles moved per `10 s`, `329-342` of `355` lights changed per minute (`18` windows, `657-1,849 s`, `v1.6.0`) · Mode 2: `628-898` of `1,244-1,250` moved, `345-355` lights changed (`18` windows, `2,518-3,710 s`, `v1.6.0`) | Mode 1: `5,375-5,512` of `8,450` vehicles moved per `10 s`, `2,048-2,078` of `2,176` lights changed per minute (`6` windows, `419-772 s`, `v1.6.0`) |
| **Mass Proxies, Control & Safety** | `carla_mass_bridge.py` / `carla_tick_rate.py` / `carla_mass_relink.py` | `1,250` vehicles + `2,500` pedestrians mirrored at **`59.2 Hz`** (`61.3 Hz` with `MaxProxies 150`) · `5/5` handovers drove on (`0.2-3.2 m` max step), `6/6` `destroy()` calls removed their proxy, `6/6` dropped-link relocations (`0` `LogMassTraffic` errors) · Mass brakes **`19.3 -> 0.0 km/h`** (`6.49 m` gap) behind a parked `hero` · `1,924` citywide parked cars (`v1.4.0`) · `sensor.other.collision` named the Mass pedestrian's proxy on both impacts | `8,450` vehicles + `17,500` pedestrians mirrored at **`15.8-15.9 Hz`** (`18.9 Hz` with the `v1.5.0` caps, `23.6 Hz` with the bridge off, `v1.6.0`) · live TM mid-block lane changes (`-1 -> -2`) and up to **`79 km/h`** on freeways (`v1.4.0`) |
| **Junction Right of Way (`SyncTrafficLights 2`)** | `carla_junction_safety.py --scenario all` | `4 x 150 s` at lights `62`, `170`, `109`: Mass-pedestrian contacts **`0`**, green onsets with a pedestrian in the path **`1/38`**, Mass-CARLA contacts **`0`** (`v1.5.0`: `8`, `6` closed by Traffic Manager cars), Mass-Mass contacts **`3`** (`v1.6.0`); a second run, with the Issue 18 fix in the client: `1`, `2/39`, `0`, `0` (`v1.6.2`) | not measured |
| **STOP Signs, Curbside Signs & Speed Limits** | `carla_sign_census.py` / `carla_traffic_lights.py --traffic` | `199` OpenDRIVE stop signals, each with a `traffic.stop` actor within `3 m` (`207` actors) and all `199` duplicate `BP_Stop01` meshes hidden by default · `197/197` speed-limit type ids carry their signal's limit · **`23/23`** Traffic Manager cars at a STOP sign stopped (`< 1.1 km/h`) and **`23/23`** drove on (`> 7.2 km/h`) within `90 s` | `2,130` stop signals, each with an actor within `3 m` (`2,140` actors) · `24/24` yield · `1,312/1,312` speed-limit type ids (`v1.6.0`) |
| **Divided-Road Turns & Ramp Crosswalks** | `zonegraph_to_roadnetwork.py` / `UCarlaZoneGraphGeometrySubsystem` | `154` turning lanes reshaped across `124` median ends (`min \|lat\| = 3.00 m` / `2.00 m` curb clearance on `Zone 222` OpenDRIVE left turn; `0` center or corner median-nose overlaps across `13` live `MassTraffic` turns) · `6` ramp crosswalks + `24` corner lanes shifted across `3` street-level ramps (`0` pedestrians stuck on ramp barriers at `TL id=53`; wait slots `0.92-1.72 m` ahead of barrier tip, crossings `1.73 m` clear) | converter and runtime rules are general (not re-measured live in `v1.6.3`) |
| **Vehicle Mirrors & Reflections** | `UCarlaVehicleMirrorSubsystem` | **`3/3` mirrors** (`center`, `left`, `right`) on `TeslaModel3`, `LincolnMKZ`, and `DodgeCharger` · mirror segmentation `Car` (`14`) (`v1.4.0`) · `r.DistanceFieldAO=0` (`0` under-car black slabs or trailing smears, `v1.6.1`) | Same `UCarlaVehicleMirrorSubsystem` (`carla.Mirrors.Enable=1`) + `300 m` behind-camera BVH retention (`v1.4.0`) + `r.DistanceFieldAO=0` (`v1.6.1`) |
| **Camera Segmentation** | `segmentation_census.py` | **`0.0 %` `Unlabeled`** settled across Run 1 (`143` px) & Run 2 (`11` px), `15` distinct labels · `0.00 %` `R > 29` | **`0.4-0.5 %` `Unlabeled`** settled across Run 1 & Run 2 · first frame `1.7 %` after a `2.6 s` spawn (`69.8 %` with the spawn wait off) · `0.00 %` `R > 29` (`v1.6.0`) |
| **LiDAR, Radar & Remote Streaming** | `verify_sensors.py` / `carla_ray_stream.py` | `7/7` sensor checks **PASS** · semantic LiDAR `273,276` pts, `284,676` ego-attached · radar `2,674` · `cast_ray` reaches the road `0.76-1.08 km` from every streaming source in `6/6` rays (`0/6` with `RayAutoStream 0`) · semantic LiDAR `1.49 %` `Unlabeled` (`v1.4.0`) | `7/7` **PASS** · semantic LiDAR `273,552` pts, `283,644` ego-attached · radar `2,948` · `6/6` rays at `1.8-3.7 km` in `0.51-1.58 s` (`0/6` with `RayAutoStream 0`, `v1.6.0`) · semantic LiDAR `1.96 %` `Unlabeled` (`v1.4.0`) |
| **Pedestrians (Measured Sidewalks)** | `carla_walkers.py` | `1` walkable island (`100 %`) · `20/20` random nav points · **`30/30` walkers moving** (median `21.0 m`) beside `1,250` mirrored vehicles | `1` walkable island (`100 %`) · `20/20` random nav points · **`30/30` walkers moving** (median `21.0 m`) beside `8,455` mirrored vehicles (`v1.6.0`) |

---

## 6. How It Works & Repository Layout

```
CityRoadExport (-run=ExportZoneGraph)
   └──► zonegraph.json
           ├──► zonegraph_to_roadnetwork.py ──► roadnetwork_to_xodr.py ──► add_signals_to_xodr.py ──► Saved/OpenDrive/<Map>.xodr
           └──► xodr_to_recast_obj.py --zonegraph ──► RecastBuilder.exe ────────────────────────────► Content/Map/Nav/<Map>.bin
```

- **Road semantics stay in Python**: The C++ `CityRoadExport` commandlet only serializes Epic's `FZoneGraphStorage` (which is not exposed to UE Python). Every conversion stage in `tools/` has `--selftest` and needs no C++ rebuild to iterate.
- **`CarlaMassBridge` (`plugins/CarlaMassBridge/`)**: Contains the bi-directional `MassTraffic <-> CARLA` traffic light and crosswalk synchroniser (`UCarlaTrafficLightActuationProcessor` and `UCarlaTrafficLightSyncProcessor`), mandatory STOP-sign enforcement and duplicate `BP_Stop01` mesh hiding (`UCarlaStopSignSubsystem`), runtime ZoneGraph geometry repairs for divided-road turns and freeway ramp crosswalks with tightened `MassTraffic` turn steering and `MassCrowd` static-obstacle recovery (`UCarlaZoneGraphGeometrySubsystem`, `UCarlaMassTurnSteeringProcessor`, `UCarlaMassCrowdUnstuckProcessor`), the Mass ECS to CARLA dormant-actor bridge with per-mesh 3D vehicle/trailer bounds (`UCarlaMassBridgeSubsystem`), spawn safety guards and lane-path right-of-way yielding (`UCarlaMassTrafficSafetySubsystem` with `CarlaMassRightOfWay`), citywide parked-vehicle environment objects and remote streaming anchors (`UCarlaParkedVehiclesAndStreamingSubsystem`), `MassCrowd` collision-sensor detection (`UCarlaMassPedestrianCollisionSubsystem`), real-time HDR vehicle rear-view and wing mirrors (`UCarlaVehicleMirrorSubsystem`), dynamic `AMassVisualizer` ISM semantic tagging, and the `FastGeoStreaming` semantic tagger (`FObjectKey`-memoized).
- **Where to edit**: `Integrate-CarlaIntoCitySample.ps1` copies plugins into `<CitySample>/Plugins/`. Always edit `plugins/CarlaMassBridge/` here or C++ files in `$CARLA_DIR` (regenerating `patches/carla-1.0-citysample.patch`), then re-integrate and rebuild; avoid editing `<CitySample>/Plugins/` directly.

```
CityRoadExport/             UE 5.8 commandlet plugin (-run=ExportZoneGraph)
plugins/CarlaMassBridge/    Traffic light & STOP sync, Mass bridge/safety/collision/parked cars, streaming anchors, HDR mirrors, and FastGeo tagger
patches/                    CARLA 1.0 patch (carla-1.0-citysample.patch) + legacy 0.10 patch
config/                     [CarlaTagger] asset-path semantic label rules
tools/                      Python converters ([--selftest]), verification clients, and PowerShell build/run drivers
docs/
  KNOWN-LIMITATIONS.md      Active caveats, engineering notes, and resolved-bug summary
  IMPLEMENTATION-PLAN.md    Stage-by-stage architecture and design record
  citysample-carla.*        3-minute 4-sensor Big_City_LVL showcase (<10 MB MP4 & GIF)
  citysample-carla-nurec.*  CARLA 1.0 + NVIDIA NuRec 3DGUT showcase (<10 MB MP4 & GIF)
ISSUES-TO-FILE.md           17 reproducible upstream CARLA issues (14 filed on carla-simulator/carla)
```

---

## 7. Troubleshooting

| Symptom | Cause & Fix |
|---|---|
| Scene renders **blinding white** | Unpatched CARLA spawns a second directional sun (`BP_Carla_Sky`). Re-run `Integrate-CarlaIntoCitySample.ps1` and `Build-CarlaCity.ps1` (`patches/carla-1.0-citysample.patch` suppresses `BP_Carla_Sky` automatically on pre-lit levels; set `weather.sun_altitude_angle = -90.0` only on older builds). |
| **Black slabs under cars** or dark trails behind moving traffic | UE 5.8's `BaseScalability.ini` sets `r.DistanceFieldAO=1` in `[GlobalIlluminationQuality@1..Cine]` after CARLA's `[ShadowQuality@0..3]` ([carla#10487](https://github.com/carla-simulator/carla/issues/10487)). Re-run `Integrate-CarlaIntoCitySample.ps1` and `Build-CarlaCity.ps1` (`v1.6.1` pins `r.DistanceFieldAO=0`). |
| `world.get_map()` → **`failed to generate map`** | Missing `Saved\OpenDrive\<MapName>.xodr`. Run Part A + `Integrate-CarlaIntoCitySample.ps1`. |
| `get_world()` **times out** right after port opens | Unreal is still compiling DDC assets or streaming initial World Partition cells. Watch `logs/run-carlacity.log` until steady ticks begin. |
| Startup **access violation** in `PreInitPostStartupScreen` | Unpatched CARLA CDO constructors loading `/Game/` assets too early. Run `Integrate-CarlaIntoCitySample.ps1` so `patches/carla-1.0-citysample.patch` is applied, then rebuild. |
| Editor hangs at **0 % CPU** on launch | Live Coding deadlocks when stdout is redirected; use `Run-CarlaCity.ps1` (passes `-NoLiveCoding`). |
| `Could not find vcvars64.bat` / `Could not find NetFxSDK` | Use `SetupWithBuildTools.bat` instead of `CarlaSetup.bat`, and run `tools/Install-NetFxSdk.ps1` if `.NET Framework 4.8 SDK` is missing. |
| Disk fills during content clone | Cloning all 513k LFS files instead of sparse content. Use `bash tools/fetch-carla-content.sh`. |
| External client (e.g. Carlamayo) reloads `Town10HD` over the city | Set the client's map name to `"Small_City_LVL"` or `"Big_City_LVL"` so its `map_name in current_map` check attaches to `Map/<MapName>` without calling `load_world()`. |

---

## 8. Known Limitations

Remaining architectural caveats are summarized below and documented in detail in **[docs/KNOWN-LIMITATIONS.md](docs/KNOWN-LIMITATIONS.md)** (upstream CARLA bugs are tracked in **[ISSUES-TO-FILE.md](ISSUES-TO-FILE.md)**):

- **World Partition streaming**: `spawn_actor()` returns once the cells within `150 m` of a new `hero` (`50 m` of other vehicles and walkers) are active, after at most `4 s`. `cast_ray()` and `ground_projection()` stream the cells along the ray first (`carla.Streaming.RayAutoStream 1`). Districts outside every streaming source show HLOD proxies labelled `Unlabeled (0)` until their cells stream in (about 20 to 25 s).
- **Mass ECS proxies**: `carla.MassBridge.Enable 1` mirrors every Mass vehicle and pedestrian (`1,250` vehicles and `2,500` pedestrians on `Small_City_LVL` at `48.6-63.0 Hz`, `8,450` and `17,500` on `Big_City_LVL` at `15.8-15.9 Hz`). Traffic Manager yields to the proxies, and `carla.MassBridge.RightOfWay 1` makes Mass vehicles yield along their lane path. A proxy that a client controls becomes a stock CARLA actor with the same id (`carla.MassBridge.ProxyControl 2`) and leaves Epic's simulation. Beyond `500 m` from every CARLA actor and the spectator, MassTraffic updates a vehicle about once per second, and its proxy moves in steps.
- **Derived speed and yield signs**: City Sample has no speed-limit or yield sign props. The `30-80 km/h` speed-limit and yield sign actors derive from Epic's ZoneGraph road classes and merge geometry. Their US plates show the nearest mph value (`30 km/h` as `20 mph`), and their type ids and Traffic Manager use the km/h value.
- **Freeway splits and ramps**: Same-direction lanes, turn pockets and lane flares share multi-lane OpenDRIVE roads with mid-block lane changes (`283` on `Small_City_LVL`, `1,601` on `Big_City_LVL`). Freeway lanes that split or merge meet at junctions, and ramp lanes more than `0.35 m` apart in height keep separate roads.
- **Junction right of way under `SyncTrafficLights 2`**: `carla.MassBridge.CrosswalkMinGreen 1` lengthens CARLA light phases until every crosswalk gets its crossing time (longest `Small_City_LVL` cycle `83.3 s`). In `4 x 150 s` on `Small_City_LVL`, Mass cars made `0` contacts with pedestrians or CARLA cars and `3` with other Mass cars ([details](docs/KNOWN-LIMITATIONS.md#15-junction-right-of-way-under-synctrafficlights-2)).
- **Mass traffic flow under `SyncTrafficLights 1`**: MassTraffic keeps moving: over `20 min` of simulation on `Small_City_LVL`, `493-667` of `1,249` vehicles moved in each `10 s`. A signalised intersection starts its next period after `8 s`, also with pedestrians still on its crosswalks, and recycled vehicles reappear on free lanes at least `50 m` from the observers ([details](docs/KNOWN-LIMITATIONS.md#16-mass-traffic-flow-under-synctrafficlights-1)).
- **Ray-tracing crash**: one of `24` server sessions in the `v1.6.0` measurements crashed in `D3D12RHI` while binding ray-tracing textures ([details](docs/KNOWN-LIMITATIONS.md#17-ray-tracing-crash-in-d3d12rhi)).

---

## 9. Citation & License

### Citing

[![DOI](https://zenodo.org/badge/DOI/10.5281/zenodo.22306770.svg)](https://doi.org/10.5281/zenodo.22306770)

```
Colley, M. citysample-carla: running Epic's City Sample as a CARLA simulator.
Zenodo. https://doi.org/10.5281/zenodo.22306770
```

`10.5281/zenodo.22306770` is the concept DOI (resolves to the latest release); version-specific DOIs and metadata are in [CITATION.cff](CITATION.cff).

### License

- **This repository** (`CityRoadExport/`, `plugins/CarlaMassBridge/`, `tools/`, `patches/`, `config/`, and documentation) is released under the **[MIT License](LICENSE)** and contains no Epic Games content.
- **City Sample and Unreal Engine** are obtained separately from Epic Games under the Unreal Engine EULA / Epic Content License. Files generated from your local City Sample installation (`zonegraph*.json`, `roadnetwork*.json`, `lights*.json`, `*.xodr`, `*.obj`, `*.bin`) are derived from Epic's content and are **not redistributed** here — regenerate them locally with the tools in `tools/`, and check Epic's license terms for your intended use.
- **CARLA** is MIT-licensed; the NuRec showcase clip (`docs/citysample-carla-nurec.*`) is rendered from CC-BY-4.0 PhysicalAI NuRec data and contains no Epic content.
