// Copyright (c) 2026 City Sample -> CARLA.
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#include "CarlaMassTrafficSafetySubsystem.h"

#include "CarlaCitySampleLog.h"
#include "CarlaMassBridgeSubsystem.h"
#include "CarlaMassRecycle.h"
#include "CarlaMassRightOfWay.h"

#include "Carla/Actor/ActorInfo.h"
#include "Carla/Actor/ActorRegistry.h"
#include "Carla/Actor/CarlaActor.h"
#include "Carla/Game/CarlaEpisode.h"
#include "Carla/Game/CarlaStatics.h"

#include "Components/PrimitiveComponent.h"
#include "Engine/World.h"
#include "GameFramework/Pawn.h"
#include "HAL/IConsoleManager.h"
#include "HAL/PlatformTime.h"

#include "Mass/EntityFragments.h"
#include "MassActorSubsystem.h"
#include "MassCommonFragments.h"
#include "MassCrowdFragments.h"
#include "MassEntityManager.h"
#include "MassEntitySubsystem.h"
#include "MassEntityView.h"
#include "MassExecutionContext.h"
#include "MassMovementFragments.h"
#include "MassRepresentationActorManagement.h"
#include "MassRepresentationFragments.h"
#include "MassRepresentationSubsystem.h"
#include "MassSimulationLOD.h"
#include "MassTraffic.h"
#include "MassTrafficFragments.h"
#include "MassTrafficMovement.h"
#include "MassTrafficSettings.h"
#include "MassTrafficSubsystem.h"
#include "MassTrafficUtils.h"
#include "MassTrafficVehicleSimulationTrait.h"
#include "MassZoneGraphNavigationFragments.h"
#include "ZoneGraphQuery.h"
#include "ZoneGraphSubsystem.h"

namespace
{
  static TAutoConsoleVariable<int32> CVarCarlaMassTrafficSafety(
      TEXT("carla.MassBridge.TrafficSafety"),
      1,
      TEXT("Enable right of way, spawn-zone clearance, lane-change cut-in guards, and "
           "stalled/damaged Mass vehicle recycling around CARLA vehicles.\n"
           "  0: off\n"
           "  1: on (default)"),
      ECVF_Default);

  static TAutoConsoleVariable<int32> CVarCarlaMassStopAtCarlaStopLine(
      TEXT("carla.MassBridge.StopAtCarlaStopLine"),
      1,
      TEXT("Stop MassTraffic vehicles with their front at the CARLA stop line of their lane "
           "while the next intersection lane is red, or yellow with room to stop. Mass lanes "
           "end up to 4 m past the CARLA stop line, where turning CARLA cars drive.\n"
           "  1: stop at the CARLA stop line (default)\n"
           "  0: stop where MassTraffic stops (v1.5.0)"),
      ECVF_Default);

  static TAutoConsoleVariable<int32> CVarCarlaMassRightOfWay(
      TEXT("carla.MassBridge.RightOfWay"),
      1,
      TEXT("Make MassTraffic vehicles yield along their ZoneGraph path: to CARLA vehicles "
           "and walkers in or crossing it, to MassCrowd pedestrians crossing it, and to "
           "conflicting Mass vehicles at intersections (permissive left turns wait for "
           "oncoming traffic).\n"
           "  0: off\n"
           "  1: on (default)"),
      ECVF_Default);

  // Under SyncTrafficLights 2, CARLA's light plan gives conflicting movements
  // green at once, so every MassTraffic vehicle needs the checks. Epic's plan
  // (modes 0 and 1) separates them. In one Mode 1 run on Small_City_LVL,
  // checks on every vehicle cut the vehicles moving per 10 s from 589 to 518
  // and raised stalled-intersection recycles from 1 to 11-30 per minute.
  constexpr float kRightOfWayRadiusEpicPlanMetres = 250.0f;

  static TAutoConsoleVariable<float> CVarCarlaMassRightOfWayRadius(
      TEXT("carla.MassBridge.RightOfWayRadius"),
      -1.0f,
      TEXT("Limit the right-of-way checks to MassTraffic vehicles within this many metres "
           "of any CARLA vehicle, CARLA walker or the spectator.\n"
           "  < 0: every MassTraffic vehicle under SyncTrafficLights 2, 250 m otherwise (default)\n"
           "  0: every simulated MassTraffic vehicle runs the checks\n"
           "  > 0: only vehicles inside that radius run them; the others keep MassTraffic's "
           "own behaviour"),
      ECVF_Default);

  // Radius in metres for this frame; 0 means every vehicle.
  float EffectiveRightOfWayRadius()
  {
      const float Radius = CVarCarlaMassRightOfWayRadius.GetValueOnGameThread();
      if (Radius >= 0.0f)
      {
          return Radius;
      }
      const IConsoleVariable *Sync =
          IConsoleManager::Get().FindConsoleVariable(TEXT("carla.MassBridge.SyncTrafficLights"),
                                                 /*bTrackFrequentCalls=*/false);
      return (Sync != nullptr && Sync->GetInt() == 2) ? 0.0f : kRightOfWayRadiusEpicPlanMetres;
  }

  static TAutoConsoleVariable<float> CVarCarlaMassPassStandingCarlaSeconds(
      TEXT("carla.MassBridge.PassStandingCarlaSeconds"),
      5.0f,
      TEXT("Seconds a CARLA vehicle must have stood in a MassTraffic vehicle's lane before "
           "that vehicle changes to an adjacent same-direction lane and drives past it. The "
           "vehicle waits behind it until then. Needs carla.MassBridge.RightOfWay 1 and the "
           "MassTraffic setting Lane Change Mode = On. A vehicle approaching a standing CARLA vehicle "
           "in a lane with a neighbour stops 11 m behind it, so that the lane change fits.\n"
           "  0: off, vehicles wait behind a standing CARLA vehicle until it moves\n"
           "  > 0: seconds of standing (default 5)"),
      ECVF_Default);

  static TAutoConsoleVariable<int32> CVarCarlaMassRightOfWayDebug(
      TEXT("carla.MassBridge.RightOfWayDebug"),
      0,
      TEXT("Log right-of-way yield counts, the processor's mean wall time per frame and "
           "the lane changes around standing CARLA vehicles every 10 s.\n"
           "  0: off (default)\n"
           "  1: counts, timing, one line per lane change\n"
           "  2: as 1, and one line per vehicle whenever its yield reason changes"),
      ECVF_Default);

  static TAutoConsoleVariable<int32> CVarCarlaMassRelocateRecycled(
      TEXT("carla.MassBridge.RelocateRecycled"),
      1,
      TEXT("Relocate recycled MassTraffic vehicles, which the MassTraffic Overseer leaves in place: its "
           "query needs a damage fragment the City Sample vehicles lack. Left in place, a recycled vehicle "
           "stays on its lane, invisible and stopped, and blocks it.\n"
           "  0: off (MassTraffic behaviour); the minute log line still counts them\n"
           "  1: once a second, move every vehicle recyclable since the previous second to a free lane "
           "far from the observer (default)"),
      ECVF_Default);

  static TAutoConsoleVariable<float> CVarCarlaMassRecycleHeldMidLane(
      TEXT("carla.MassBridge.RecycleHeldMidLane"),
      0.0f,
      TEXT("Recycle a MassTraffic vehicle that has stood this many seconds at least 20 m before the end of a "
           "non-intersection lane, closer than 15 m behind the vehicle it follows, while that vehicle is on "
           "neither its lane nor the lane it continues onto, no obstacle is ahead and the bridge does not hold "
           "it for right of way. A MassTraffic vehicle that starts a lane change keeps the vehicle ahead on its "
           "initial lane as a reference until it has moved sideways past it, and its lane change advances only "
           "as it drives forward: when that vehicle stops in a queue, the lane changer stands across both lanes "
           "until it moves. In a 45-minute Mode 1 run such holds lasted about a minute, and 120 s recycled 1 "
           "vehicle in 9.4 minutes without changing the traffic flow.\n"
           "  0: off (default)\n"
           "  > 0: seconds"),
      ECVF_Default);

  // Vehicles recycled by carla.MassBridge.RecycleHeldMidLane, for the minute log line; the
  // first ones are logged one by one with the references they waited on.
  namespace HeldMidLane
  {
    int32 Recycled = 0;
    int32 Logged = 0;
    constexpr int32 kMaxLogged = 40;
  }

  // Relocates recycled MassTraffic vehicles once a second, after all ticks of a frame,
  // where Mass is not processing. See CarlaMassRecycle::RelocateRecyclableVehicles.
  namespace RecycledRelocation
  {
    FDelegateHandle Handle;
    TWeakObjectPtr<UWorld> SweepWorld;
    TSet<FMassEntityHandle> Seen;
    double LastSweep = -1.0;
    double LastLog = -1.0;
    int32 Relocated = 0;
    int32 NoLane = 0;
    int32 Unlinked = 0;
    int32 Relinked = 0;

    void Reset()
    {
      SweepWorld.Reset();
      Seen.Reset();
      LastSweep = -1.0;
      LastLog = -1.0;
      Relocated = 0;
      NoLane = 0;
      Unlinked = 0;
      Relinked = 0;
    }

    void AfterActorTick(UWorld *World, ELevelTick, float)
    {
      if (World == nullptr || !World->IsGameWorld())
      {
        return;
      }
      if (SweepWorld.Get() != World)
      {
        if (SweepWorld.IsValid())
        {
          return;
        }
        Reset();
        SweepWorld = World;
      }
      const double Now = World->GetTimeSeconds();
      if (LastSweep >= 0.0 && Now - LastSweep < 1.0)
      {
        return;
      }
      LastSweep = Now;
      UMassEntitySubsystem *EntitySub = World->GetSubsystem<UMassEntitySubsystem>();
      if (EntitySub == nullptr || EntitySub->GetMutableEntityManager().IsProcessing())
      {
        return;
      }
      TArray<FVector, TInlineAllocator<1>> Observers;
      if (const UCarlaMassBridgeSubsystem *Bridge = World->GetSubsystem<UCarlaMassBridgeSubsystem>())
      {
        Observers.Add(Bridge->GetObserverLocation());
      }
      // With relocation off nothing is eligible: the sweep only counts.
      const TSet<FMassEntityHandle> NoneEligible;
      const bool bRelocate = CVarCarlaMassRelocateRecycled.GetValueOnGameThread() != 0;
      TSet<FMassEntityHandle> StillRecyclable;
      const CarlaMassRecycle::FRelocationSweep Sweep = CarlaMassRecycle::RelocateRecyclableVehicles(
          EntitySub->GetMutableEntityManager(), World, Observers, bRelocate ? Seen : NoneEligible,
          StillRecyclable, /*MaxMoves=*/64);
      Seen = MoveTemp(StillRecyclable);
      Relocated += Sweep.Relocated;
      NoLane += Sweep.NoLane;
      Unlinked += Sweep.Unlinked;
      Relinked += Sweep.Relinked;
      if (LastLog < 0.0)
      {
        LastLog = Now;
      }
      if (Now - LastLog >= 60.0)
      {
        if (Sweep.Recyclable > 0 || Relocated + NoLane + Unlinked + HeldMidLane::Recycled > 0)
        {
          UE_LOG(LogCarlaCitySample, Log,
                 TEXT("Recycled MassTraffic vehicles: relocated %d in %.0f s, %d of them missing from their lane's "
                      "next-vehicle links (relocation %s; %d times no free lane, %d times refused); %d recyclable "
                      "now, %d of them matched by the "
                      "Overseer's query; %d free lanes, %d lanes the Overseer would move one to; %d recycled "
                      "after standing behind a vehicle on another lane"),
                 Relocated, Now - LastLog, Relinked, bRelocate ? TEXT("on") : TEXT("off"), NoLane, Unlinked,
                 Sweep.Recyclable,
                 Sweep.OverseerVisible, Sweep.FreeLanes, Sweep.OverseerLanes, HeldMidLane::Recycled);
        }
        LastLog = Now;
        Relocated = 0;
        NoLane = 0;
        Unlinked = 0;
        Relinked = 0;
        HeldMidLane::Recycled = 0;
      }
    }
  }

  enum EYieldReason : uint8
  {
    YieldNone = 0,
    YieldCarlaInPath = 1,
    YieldCarlaCrossing = 2,
    YieldPedestrian = 3,
    YieldMassPriority = 4,
  };

  struct FActiveCarlaVehicle
  {
    uint32 Id = 0;
    FVector Pos = FVector::ZeroVector;
    FVector Fwd2D = FVector::ForwardVector;
    FVector Right2D = FVector::RightVector;
    FVector Vel = FVector::ZeroVector;
    float SpeedCmS = 0.0f;
    float HalfLengthCm = 245.0f;
    float HalfWidthCm = 105.0f;
    bool bNewlySpawned = false;
  };

  /// What one Mass vehicle looks like to the others this frame.
  struct FMassVehicleState
  {
    FMassEntityHandle Entity;
    FVector2D Pos = FVector2D::ZeroVector;
    float Z = 0.0f;
    float HalfLen = 240.0f;
    float HalfWid = 100.0f;
    float Speed = 0.0f;
    float SpeedLimit = 1000.0f;
    FZoneGraphDataHandle DataHandle;
    int32 LaneIndex = INDEX_NONE;
    float DistAlong = 0.0f;
    float LaneLength = 0.0f;
    const FZoneGraphTrafficLaneData *NextLane = nullptr;
  };

  struct FYieldDecision
  {
    /// Path arc length at which the vehicle centre must stop.
    float StopS = TNumericLimits<float>::Max();
    /// Bumper gap to an agent ahead that moves along the path.
    float FollowGap = TNumericLimits<float>::Max();
    uint8 Reason = YieldNone;
    bool bWaiting = false; // yielding to a mover, not blocked by a standing obstacle
    FVector2D AgentPos = FVector2D::ZeroVector; // for RightOfWayDebug 2
    float AgentSpeed = 0.0f;
    uint32 AgentId = 0;            // CARLA actor id when the agent is a CARLA vehicle
    bool bAgentIsCarlaVehicle = false;
    float ObstacleGap = -1.0f;     // bumper gap to a standing agent in the path
  };

  uint64 LaneKey(const FZoneGraphDataHandle &Data, int32 LaneIndex)
  {
    return (static_cast<uint64>(Data.Index) << 32) | static_cast<uint32>(LaneIndex);
  }

  FIntPoint GridCell(const FVector2D &P)
  {
    return FIntPoint(FMath::FloorToInt32(P.X / 1000.0), FMath::FloorToInt32(P.Y / 1000.0));
  }

  /// 0 left, 1 right, 2 straight. Higher goes first between open lanes.
  int32 MovementPriority(const FZoneGraphTrafficLaneData &Lane)
  {
    return Lane.bTurnsLeft ? 0 : (Lane.bTurnsRight ? 1 : 2);
  }

  float HalfWidthFromRadius(float Radius)
  {
    return FMath::Clamp(0.4f * Radius, 90.0f, 130.0f);
  }

  /// MassTraffic's own half length and half width of a vehicle, or estimates
  /// from its agent radius when the archetype has no simulation parameters.
  void VehicleDimensions(const FMassTrafficVehicleSimulationParameters *Sim, float Radius,
                         float &OutHalfLen, float &OutHalfWid)
  {
    OutHalfLen = (Sim != nullptr && Sim->HalfLength > 50.0f) ? Sim->HalfLength : FMath::Max(160.0f, Radius);
    OutHalfWid = (Sim != nullptr && Sim->HalfWidth > 35.0f) ? Sim->HalfWidth : HalfWidthFromRadius(Radius);
  }

  /// Everything the right-of-way check reads besides the vehicle itself.
  struct FRightOfWayWorld
  {
    const TArray<CarlaRightOfWay::FAgent> *CarlaAgents = nullptr;
    const TArray<CarlaRightOfWay::FAgent> *Pedestrians = nullptr;
    const TMap<FIntPoint, TArray<int32>> *PedestrianGrid = nullptr;
    const TArray<FMassVehicleState> *Vehicles = nullptr;
    const TMap<uint64, TArray<int32>> *VehiclesOnLane = nullptr;
    const TMap<uint64, TArray<int32>> *VehiclesBoundForLane = nullptr;
    const UZoneGraphSubsystem *ZoneGraph = nullptr;
    const UMassTrafficSubsystem *Traffic = nullptr;
    CarlaRightOfWay::FConflictCache *Conflicts = nullptr;
    float Accel = 300.0f;
    /// Stop kPassStagingGap behind a standing CARLA vehicle that a lane change can pass.
    bool bStageForPass = false;
  };

  // Seconds by which a vehicle must clear a conflict area before the one with
  // right of way arrives, or may enter after it left. Measured on
  // Small_City_LVL: with 1.2 s / 0.5 s between Mass vehicles, a left turner
  // that slowed inside the conflict area was hit by the oncoming car it had
  // planned to pass in front of.
  constexpr float kClearBeforeCarla = 2.0f;
  constexpr float kEnterAfterCarla = 1.0f;
  constexpr float kClearBeforePedestrian = 1.5f;
  constexpr float kEnterAfterPedestrian = 1.0f;
  constexpr float kClearBeforeMass = 2.0f;
  constexpr float kEnterAfterMass = 1.0f;
  // Deceleration (cm/s^2) up to which a vehicle still counts as able to stop.
  constexpr float kStopDecel = 600.0f;
  constexpr float kPredictionHorizon = 6.0f;
  // Bumper gaps kept to a standing CARLA vehicle or pedestrian in the path.
  constexpr float kStandingVehicleGap = 150.0f;
  constexpr float kStandingPedestrianGap = 200.0f;
  // Bumper gap at which a vehicle stops behind a standing CARLA vehicle when it can
  // pass it by a lane change. A lane change blends the body across over at least
  // kPassMinProgression of lane distance, and the body must be clear of the standing
  // vehicle's lane before its front reaches the rear of that vehicle.
  constexpr float kPassStagingGap = 1100.0f;
  constexpr float kPassMinProgression = 1200.0f;
  constexpr float kPassMaxProgression = 2000.0f;

  const TCHAR *YieldReasonName(uint8 Reason)
  {
    switch (Reason)
    {
    case YieldCarlaInPath:
      return TEXT("carla_in_path");
    case YieldCarlaCrossing:
      return TEXT("carla_crossing");
    case YieldPedestrian:
      return TEXT("pedestrian");
    case YieldMassPriority:
      return TEXT("mass_priority");
    default:
      return TEXT("none");
    }
  }

  /// A vehicle whose centre has passed DistanceToZone by 50 cm, or that cannot
  /// stop before that point, goes first. DistanceToZone is measured to the
  /// centre position 50 cm before the conflict area, and a yielding vehicle
  /// stops 150 cm before that, so it keeps waiting after a 2 m overshoot. Every
  /// vehicle applies the same test to itself and to the others, so two
  /// vehicles never both wait for each other.
  bool IsCommitted(float DistanceToZone, float Speed)
  {
    const float Room = DistanceToZone + 50.0f;
    return Room <= 0.0f || (Speed * Speed) / (2.0f * Room) > kStopDecel;
  }

  /// When a vehicle reaches Distance: at its current speed, even above Limit,
  /// because it may not have slowed for a turn yet.
  float TimeIn(float Distance, float Speed, float Accel, float Limit)
  {
    return CarlaRightOfWay::TimeToTravel(Distance, Speed, Accel, Limit);
  }

  /// When a vehicle has covered Distance: no faster than Limit.
  float TimeOut(float Distance, float Speed, float Accel, float Limit)
  {
    return CarlaRightOfWay::TimeToTravel(Distance, FMath::Min(Speed, Limit), Accel, Limit);
  }

  FYieldDecision DecideRightOfWay(const FRightOfWayWorld &W, const FMassVehicleState &V,
                                  const FVector2D &VFwd, CarlaRightOfWay::FPath &Path,
                                  CarlaRightOfWay::FOccupancy &Occupancy)
  {
    using namespace CarlaRightOfWay;
    FYieldDecision Out;
    const FZoneGraphStorage *Storage = W.ZoneGraph->GetZoneGraphStorage(V.DataHandle);
    const FMassTrafficZoneGraphData *Traffic =
        Storage != nullptr ? W.Traffic->GetTrafficZoneGraphData(V.DataHandle) : nullptr;
    if (Traffic == nullptr)
    {
      return Out;
    }
    const float Lookahead = FMath::Clamp(V.Speed * 4.0f + 2500.0f, 3000.0f, 7000.0f);
    BuildPath(*Storage, *Traffic, V.LaneIndex, V.DistAlong, V.NextLane, Lookahead, 100.0f, V.Pos, Path);
    if (Path.Samples.Num() < 2)
    {
      return Out;
    }

    const float HalfLen = V.HalfLen;
    const float HalfWid = V.HalfWid;
    // The lowest speed limit on the path up to S: MassTraffic slows for turns.
    auto LimitUpTo = [&](float S)
    {
      float Limit = V.SpeedLimit;
      for (int32 I = 1; I < Path.Spans.Num() && Path.Spans[I].SAtLaneStart < S; ++I)
      {
        if (Path.Spans[I].Lane != nullptr)
        {
          Limit = FMath::Min(Limit, static_cast<float>(Path.Spans[I].Lane->ConstData.SpeedLimit));
        }
      }
      return Limit;
    };
    auto Consider = [&Out](float StopS, uint8 Reason, bool bWaiting, const FVector2D &AgentPos, float AgentSpeed,
                           const FAgent *Agent = nullptr, float ObstacleGap = -1.0f)
    {
      if (StopS < Out.StopS)
      {
        Out.StopS = StopS;
        Out.Reason = Reason;
        Out.bWaiting = bWaiting;
        Out.AgentPos = AgentPos;
        Out.AgentSpeed = AgentSpeed;
        Out.AgentId = Agent != nullptr ? Agent->Id : 0;
        Out.bAgentIsCarlaVehicle = Agent != nullptr && Agent->Kind == EAgentKind::CarlaVehicle;
        Out.ObstacleGap = ObstacleGap;
      }
    };
    auto CanStopBefore = [&](float StopS)
    {
      return StopS > 0.0f && (V.Speed * V.Speed) / (2.0f * StopS) <= kStopDecel;
    };

    // CARLA vehicles and walkers, MassCrowd pedestrians.
    auto TestAgent = [&](const FAgent &A)
    {
      if (FMath::Abs(A.Z - V.Z) > 400.0f)
      {
        return;
      }
      const bool bPed = (A.Kind != EAgentKind::CarlaVehicle);
      const float Reach = A.Speed * kPredictionHorizon + HalfLen + HalfWid + A.HalfLen + A.HalfWid + 300.0f;
      if (!Path.Bounds.ExpandBy(Reach).IsInsideOrOn(A.Pos))
      {
        return;
      }
      const double AlongNow = (A.Pos - V.Pos) | VFwd;
      if (AlongNow < -(HalfLen + A.HalfLen))
      {
        return; // behind this vehicle
      }
      // An agent already touching this vehicle's rear half, such as a CARLA car
      // placed onto it or one that ran into it, is left behind by driving on.
      // Yielding to it would hold both vehicles in place for good.
      if (AlongNow <= 0.0 &&
          BoxesOverlap(V.Pos, VFwd, HalfLen, HalfWid, A.Pos, A.Fwd, A.HalfLen, A.HalfWid))
      {
        return;
      }
      const float Corridor = HalfWid + (bPed ? 40.0f : 30.0f);
      const uint8 InPath = bPed ? YieldPedestrian : YieldCarlaInPath;

      // A standing agent, a lead agent moving along the path, and an agent
      // heading straight at this vehicle inside its corridor block the path
      // where they are now. Every other mover is predicted along its heading
      // and yaw rate.
      const bool bStanding = A.Speed < (bPed ? 30.0f : 100.0f);
      bool bLead = false;
      bool bHeadOn = false;
      if (!bStanding)
      {
        double Best = TNumericLimits<double>::Max();
        const FPathSample *Nearest = nullptr;
        for (const FPathSample &Sample : Path.Samples)
        {
          const double D = FVector2D::DistSquared(Sample.P, A.Pos);
          if (D < Best)
          {
            Best = D;
            Nearest = &Sample;
          }
        }
        if (Nearest != nullptr)
        {
          const double Along = (A.Vel / A.Speed) | Nearest->T;
          bLead = Along > 0.8 && Best < FMath::Square(HalfWid + A.HalfWid + 300.0f);
          bHeadOn = Along < -0.8 && Best < FMath::Square(Corridor + A.HalfWid);
        }
      }
      if (bStanding || bLead || bHeadOn)
      {
        float STouch = 0.0f;
        if (!FirstStaticOverlap(Path, HalfLen, Corridor, A, STouch))
        {
          return;
        }
        if (STouch <= Path.Samples[0].S + 1.0f &&
            !FirstStaticOverlap(Path, HalfLen, HalfWid, A, STouch))
        {
          // Only the lateral margin touches it, beside this vehicle: a car in
          // the next lane, which this vehicle passes.
          return;
        }
        // From the vehicle's position, STouch is the bumper gap along the path.
        const float Gap = STouch - Path.Samples[0].S;
        if (bLead)
        {
          if (Gap < Out.FollowGap)
          {
            Out.FollowGap = Gap;
            if (Out.StopS == TNumericLimits<float>::Max())
            {
              Out.Reason = InPath;
              Out.AgentPos = A.Pos;
              Out.AgentSpeed = A.Speed;
            }
          }
          return;
        }
        float HoldGap = bPed ? kStandingPedestrianGap : kStandingVehicleGap;
        if (W.bStageForPass && bStanding && !bPed && A.Kind == EAgentKind::CarlaVehicle)
        {
          // Stay far enough back for a lane change when the lane has a neighbour, the
          // standing vehicle is in this lane, the lane does not end at a closed light
          // (a queue at a red light stays close), and the vehicle can still stop there.
          const FZoneGraphTrafficLaneData *Own = Path.Spans.IsEmpty() ? nullptr : Path.Spans[0].Lane;
          const bool bQueueAtLight = V.NextLane != nullptr && V.NextLane->ConstData.bIsIntersectionLane &&
                                     (!V.NextLane->bIsOpen || V.NextLane->bIsAboutToClose);
          if (Own != nullptr && (Own->LeftLane != nullptr || Own->RightLane != nullptr) &&
              Own->ConstData.bIsLaneChangingLane && !bQueueAtLight &&
              Gap + HalfLen < V.LaneLength - V.DistAlong &&
              V.Speed * V.Speed / (2.0f * kStopDecel) <= Gap - kPassStagingGap)
          {
            HoldGap = kPassStagingGap;
          }
        }
        Consider(Gap - HoldGap, InPath, false, A.Pos, A.Speed, &A, bPed ? -1.0f : Gap);
        return;
      }

      PredictOccupancy(Path, A, Corridor, kPredictionHorizon, Occupancy);
      if (Occupancy.IsEmpty())
      {
        return;
      }
      // First path segment this vehicle would share with the agent, within the
      // given time gaps, if it drove on.
      auto FirstConflict = [&](float ClearBefore, float EnterAfter, float &OutS)
      {
        for (const FSegmentOccupancy &Seg : Occupancy)
        {
          const float Limit = LimitUpTo(Seg.S1 + HalfLen);
          const float TVIn = TimeIn(Seg.S0 - HalfLen, V.Speed, W.Accel, Limit);
          const float TVOut = TimeOut(Seg.S1 + HalfLen, V.Speed, W.Accel, Limit);
          if (!(TVOut + ClearBefore <= Seg.T0 || TVIn >= Seg.T1 + EnterAfter))
          {
            OutS = Seg.S0;
            return true;
          }
        }
        return false;
      };
      float SConflict = 0.0f;
      if (!FirstConflict(bPed ? kClearBeforePedestrian : kClearBeforeCarla,
                         bPed ? kEnterAfterPedestrian : kEnterAfterCarla, SConflict))
      {
        return;
      }
      const float StopS = SConflict - HalfLen - (bPed ? 150.0f : 100.0f);
      float Unused = 0.0f;
      if (!CanStopBefore(StopS) && !FirstConflict(0.0f, 0.0f, Unused))
      {
        return; // too late to stop, and it gets through without contact
      }
      Consider(FMath::Max(0.0f, StopS), bPed ? YieldPedestrian : YieldCarlaCrossing, true, A.Pos, A.Speed);
    };

    for (const FAgent &A : *W.CarlaAgents)
    {
      TestAgent(A);
    }
    const FBox2D PedBox = Path.Bounds.ExpandBy(1200.0);
    const FIntPoint C0 = GridCell(PedBox.Min);
    const FIntPoint C1 = GridCell(PedBox.Max);
    for (int32 X = C0.X; X <= C1.X; ++X)
    {
      for (int32 Y = C0.Y; Y <= C1.Y; ++Y)
      {
        if (const TArray<int32> *Cell = W.PedestrianGrid->Find(FIntPoint(X, Y)))
        {
          for (const int32 Idx : *Cell)
          {
            TestAgent((*W.Pedestrians)[Idx]);
          }
        }
      }
    }

    // Conflicting Mass vehicles inside intersections.
    for (int32 SpanIdx = 0; SpanIdx < Path.Spans.Num(); ++SpanIdx)
    {
      const FPathSpan &Span = Path.Spans[SpanIdx];
      const FZoneGraphTrafficLaneData *LaneA = Span.Lane;
      if (LaneA == nullptr || !LaneA->ConstData.bIsIntersectionLane)
      {
        continue;
      }
      int32 PriorityV;
      if (LaneA->bIsOpen)
      {
        PriorityV = MovementPriority(*LaneA);
      }
      else if (SpanIdx == 0)
      {
        PriorityV = 3; // clearing the junction after its light closed
      }
      else
      {
        continue; // MassTraffic stops it at the stop line
      }
      // Both vehicles of a pair use the same kinematics, so they agree on who
      // arrives first.
      const float VLimit = FMath::Min(V.SpeedLimit, static_cast<float>(LaneA->ConstData.SpeedLimit));

      for (const FLaneConflict &Conflict : W.Conflicts->Get(*Storage, *Traffic, Span.LaneIndex))
      {
        const FZoneGraphTrafficLaneData *LaneB = Traffic->GetTrafficLaneData(Conflict.OtherLane);
        if (LaneB == nullptr)
        {
          continue;
        }
        const float VZoneStart = Span.SAtLaneStart + Conflict.AIn - HalfLen - 50.0f;
        const float VZoneEnd = Span.SAtLaneStart + Conflict.AOut + HalfLen + 50.0f;
        if (IsCommitted(VZoneStart, V.Speed))
        {
          continue; // the others yield to it
        }
        const float TVIn = TimeIn(VZoneStart, V.Speed, W.Accel, VLimit);
        const float TVOut = TimeOut(VZoneEnd, V.Speed, W.Accel, VLimit);
        const float LaneBLimit = static_cast<float>(LaneB->ConstData.SpeedLimit);

        enum class EWhere : uint8
        {
          OnLane,   // on LaneB
          BoundFor, // on the lane before LaneB, turning into it
          Exited,   // on the lane after LaneB, its rear possibly still in the area
        };
        auto TestOther = [&](int32 OtherIdx, EWhere Where)
        {
          const FMassVehicleState &O = (*W.Vehicles)[OtherIdx];
          if (O.Entity == V.Entity)
          {
            return;
          }
          if (Where == EWhere::BoundFor && !LaneB->bIsOpen)
          {
            return; // waits at its stop line
          }
          const int32 PriorityO = (Where != EWhere::BoundFor && !LaneB->bIsOpen) || Where == EWhere::Exited
                                      ? 3
                                      : MovementPriority(*LaneB);
          const float DO = Where == EWhere::OnLane     ? O.DistAlong
                           : Where == EWhere::BoundFor ? O.DistAlong - O.LaneLength
                                                       : LaneB->Length + O.DistAlong;
          const float OZoneStart = Conflict.BIn - O.HalfLen - 50.0f;
          const float OZoneEnd = Conflict.BOut + O.HalfLen + 50.0f;
          if (DO >= OZoneEnd)
          {
            return; // already through
          }
          const float OLimit = FMath::Min(O.SpeedLimit, LaneBLimit);
          const float TOIn = TimeIn(OZoneStart - DO, O.Speed, W.Accel, OLimit);
          if (TOIn > 8.0f)
          {
            return;
          }
          const float TOOut = TimeOut(OZoneEnd - DO, O.Speed, W.Accel, OLimit);
          // A vehicle in the conflict area, or too close to stop before it,
          // goes first whatever its priority.
          const bool bOCommitted = IsCommitted(OZoneStart - DO, O.Speed);
          if (!bOCommitted && O.Speed < 50.0f)
          {
            // Standing short of the area. It runs this check before it moves
            // off and then yields to this vehicle if this one has committed,
            // so a stopped queue cannot hold a turning vehicle forever.
            return;
          }
          bool bVYields;
          if (bOCommitted)
          {
            bVYields = true;
          }
          else if (PriorityO != PriorityV)
          {
            bVYields = PriorityO > PriorityV;
          }
          else
          {
            bVYields = TOIn < TVIn - 0.05f ||
                       (FMath::Abs(TOIn - TVIn) <= 0.05f && O.Entity.Index < V.Entity.Index);
          }
          if (!bVYields || TVOut + kClearBeforeMass <= TOIn || TVIn >= TOOut + kEnterAfterMass)
          {
            return;
          }
          Consider(VZoneStart - 150.0f, YieldMassPriority, true, O.Pos, O.Speed);
        };

        const uint64 KeyB = LaneKey(V.DataHandle, Conflict.OtherLane);
        if (const TArray<int32> *On = W.VehiclesOnLane->Find(KeyB))
        {
          for (const int32 Idx : *On)
          {
            TestOther(Idx, EWhere::OnLane);
          }
        }
        if (const TArray<int32> *Bound = W.VehiclesBoundForLane->Find(KeyB))
        {
          for (const int32 Idx : *Bound)
          {
            TestOther(Idx, EWhere::BoundFor);
          }
        }
        // A vehicle that left LaneB, for example to stop at a crosswalk just
        // past the junction, can still block it with its rear.
        if (Conflict.BOut + 700.0f > LaneB->Length)
        {
          for (const FZoneGraphTrafficLaneData *Next : LaneB->NextLanes)
          {
            if (Next == nullptr)
            {
              continue;
            }
            if (const TArray<int32> *Exited = W.VehiclesOnLane->Find(LaneKey(V.DataHandle, Next->LaneHandle.Index)))
            {
              for (const int32 Idx : *Exited)
              {
                TestOther(Idx, EWhere::Exited);
              }
            }
          }
        }
      }
    }
    return Out;
  }

  // Lane changes ------------------------------------------------------------
  //
  // MassTraffic starts lane changes in TryStartingNewLaneChange, which is file-static
  // and refuses vehicles at speed 0. The steps below repeat it from its exported parts
  // (MassTrafficLaneChangingProcessor.cpp, 5.8):
  //   1. choose the lane and the distance on it (here: adjacent lane, closest point);
  //   2. gap test on the target lane (here: own test, standing vehicles allowed);
  //   3. TeleportVehicleToAnotherLane: the vehicle is logically on the target lane at
  //      once, with next-vehicle links and lane occupancy moved;
  //   4. BeginLaneChangeProgression: the body is drawn offset towards the old lane and
  //      the offset shrinks with the distance driven (AdjustVehicleTransformDuringLaneChange,
  //      applied by the interpolation, physics and control processors to every LOD).
  // MassTraffic ends a progression only when the vehicle drives past its end distance.

  enum EPassResult : uint8
  {
    PassOk = 0,
    PassNoLane = 1,        // no adjacent lane
    PassLaneRule = 2,      // lane flags, intersection, merge/split, lane change in progress
    PassGapShort = 3,      // too little room before the standing vehicle
    PassTargetBusy = 4,    // Mass vehicle on the target lane too close or lane changing
    PassCarlaOnTarget = 5, // CARLA agent or pedestrian on the target lane
    PassGeometry = 6,      // lane location, lane start or end, missing neighbours
    PassTeleport = 7,      // TeleportVehicleToAnotherLane refused
    PassResultCount = 8,
  };
  static_assert(PassResultCount == 8, "UCarlaMassTrafficSafetySubsystem::PassBlockCounts has 8 entries");

  const TCHAR *PassResultName(uint8 Result)
  {
    switch (Result)
    {
    case PassNoLane:
      return TEXT("no adjacent lane");
    case PassLaneRule:
      return TEXT("lane rules");
    case PassGapShort:
      return TEXT("gap before obstacle");
    case PassTargetBusy:
      return TEXT("target lane busy");
    case PassCarlaOnTarget:
      return TEXT("agent on target lane");
    case PassGeometry:
      return TEXT("geometry");
    case PassTeleport:
      return TEXT("teleport refused");
    default:
      return TEXT("ok");
    }
  }

  constexpr double kPassExemptSeconds = 20.0;
  constexpr double kPassRetrySeconds = 0.5;

  /// Lane distance over which the body blends across. At most 20 m, because the path
  /// the right-of-way check builds fades the vehicle's offset from the lane over 20 m,
  /// and the drawn offset (a cubic spline over this distance) must stay below it.
  float PassProgressionLength(float Speed)
  {
    return FMath::Clamp(Speed * 1.5f, kPassMinProgression, kPassMaxProgression);
  }

  /// Bumper gap to the standing vehicle needed to start a lane change over
  /// Progression: the body is across when the front has driven 60 % of it, plus the
  /// 1.5 m stopping gap and a margin.
  float PassRequiredGap(float Progression)
  {
    return 0.6f * Progression + 250.0f;
  }

  /// Lane flags MassTraffic requires of both lanes of a lane change
  /// (FilterLaneForLaneChangeSuitability, without its density test).
  bool LaneAllowsLaneChange(const FZoneGraphTrafficLaneData &Lane)
  {
    return !Lane.ConstData.bIsIntersectionLane && Lane.MergingLanes.IsEmpty() && Lane.SplittingLanes.IsEmpty() &&
           !(Lane.bIsDownstreamFromIntersection && Lane.NumVehiclesApproachingLane > 0);
  }

  /// The fragments of the vehicle that changes lane.
  struct FVehicleFragments
  {
    FMassEntityHandle Entity;
    const FTransformFragment *Transform = nullptr;
    FMassTrafficVehicleControlFragment *Control = nullptr;
    const FAgentRadiusFragment *Radius = nullptr;
    const FMassTrafficRandomFractionFragment *RandomFraction = nullptr;
    FMassZoneGraphLaneLocationFragment *LaneLocation = nullptr;
    FMassTrafficNextVehicleFragment *NextVehicle = nullptr;
    FMassTrafficObstacleAvoidanceFragment *Avoidance = nullptr;
    FMassTrafficVehicleLightsFragment *Lights = nullptr;
    FMassTrafficVehicleLaneChangeFragment *LaneChange = nullptr;
  };

  struct FLaneMove
  {
    FZoneGraphTrafficLaneData *From = nullptr;
    FZoneGraphTrafficLaneData *To = nullptr;
    bool bToLeft = false;
    /// Lane distance on To over which the body blends across.
    float Progression = kPassMinProgression;
    /// Lateral distance the body starts from the To lane centre line; < 0 for the lane separation.
    float StartOffset = -1.0f;
    /// End the lane change in progress (the move returns it) before moving.
    bool bEndProgressionFirst = false;
  };

  /// The vehicle's centre on a lane and the stretch of that lane it will occupy.
  struct FLaneRegion
  {
    const FZoneGraphStorage *Storage = nullptr;
    const FZoneGraphTrafficLaneData *Lane = nullptr;
    float Dist = 0.0f;   // vehicle centre
    float Length = 0.0f; // lane distance the move takes
    float HalfLen = 240.0f;
    float HalfWid = 100.0f;
    float Speed = 300.0f; // speed assumed while moving
    float Z = 0.0f;
  };

  struct FLaneNeighbour
  {
    FMassEntityHandle Entity;
    float Dist = 0.0f;
    float HalfLen = 240.0f;
    float Speed = 0.0f;
    bool bChangingLane = false;
  };

  /// Largest distance between the start points or the end points of two lanes
  /// (MassTraffic's GetMaxDistanceBetweenLanes).
  float MaxLaneSeparation(const FZoneGraphStorage &Storage, int32 LaneA, int32 LaneB)
  {
    const FZoneLaneData &A = Storage.Lanes[LaneA];
    const FZoneLaneData &B = Storage.Lanes[LaneB];
    return FMath::Max(FVector::Dist(Storage.LanePoints[A.PointsBegin], Storage.LanePoints[B.PointsBegin]),
                      FVector::Dist(Storage.LanePoints[A.PointsEnd - 1], Storage.LanePoints[B.PointsEnd - 1]));
  }

  /// The point of ToLane closest to the centre line of FromLane at FromDist, as
  /// TryStartingNewLaneChange finds it.
  bool LocateOnLane(const FZoneGraphStorage &Storage, const FZoneGraphLaneHandle &FromLane, float FromDist,
                    const FZoneGraphLaneHandle &ToLane, float SearchScale, float &OutToDist, float &OutSeparation,
                    FVector &OutToPos)
  {
    if (!Storage.Lanes.IsValidIndex(FromLane.Index) || !Storage.Lanes.IsValidIndex(ToLane.Index))
    {
      return false;
    }
    FZoneGraphLaneLocation From;
    if (!UE::ZoneGraph::Query::CalculateLocationAlongLane(Storage, FromLane, FromDist, From) || !From.IsValid())
    {
      return false;
    }
    FZoneGraphLaneLocation To;
    float DistSq = -1.0f;
    const float Range = SearchScale * MaxLaneSeparation(Storage, FromLane.Index, ToLane.Index);
    if (!UE::ZoneGraph::Query::FindNearestLocationOnLane(Storage, ToLane, From.Position, Range, To, DistSq) ||
        !To.IsValid() || DistSq < 0.0f)
    {
      return false;
    }
    OutToDist = To.DistanceAlongLane;
    OutSeparation = FMath::Sqrt(DistSq);
    OutToPos = To.Position;
    return true;
  }

  /// Vehicle behind and vehicle ahead of Self on its own lane, as
  /// FindNearbyVehiclesOnLane_RelativeToVehicleEntity finds them. False if the
  /// next-vehicle links of the lane do not reach Self.
  bool FindNeighboursOnOwnLane(const FMassEntityManager &EM, const FZoneGraphTrafficLaneData &Lane,
                               FMassEntityHandle Self, const FMassTrafficNextVehicleFragment &SelfNext,
                               FMassEntityHandle &OutBehind, FMassEntityHandle &OutAhead)
  {
    OutBehind.Reset();
    OutAhead.Reset();
    const FMassEntityHandle Next = SelfNext.GetNextVehicle();
    if (Next.IsSet())
    {
      const FMassEntityView View(EM, Next);
      const FMassZoneGraphLaneLocationFragment *NextLoc = View.GetFragmentDataPtr<FMassZoneGraphLaneLocationFragment>();
      if (NextLoc != nullptr && NextLoc->LaneHandle == Lane.LaneHandle)
      {
        OutAhead = Next;
      }
    }
    if (Lane.TailVehicle == Self)
    {
      return true;
    }
    bool bFound = false;
    Lane.ForEachVehicleOnLane(EM,
        [&](const FMassEntityView &View, FMassTrafficNextVehicleFragment &Follower, FMassZoneGraphLaneLocationFragment &) -> bool
        {
          if (Follower.GetNextVehicle() == Self)
          {
            OutBehind = View.GetEntity();
            bFound = true;
            return false;
          }
          return true;
        });
    return bFound;
  }

  /// The tail vehicle of Lane's next lanes nearest to Pos (MassTraffic's
  /// FindNearestTailVehicleOnNextLanes, Tail type).
  FMassEntityHandle NearestTailOnNextLanes(const FMassEntityManager &EM, const FZoneGraphTrafficLaneData &Lane,
                                           const FVector &Pos)
  {
    FMassEntityHandle Nearest;
    double NearestSq = TNumericLimits<double>::Max();
    for (const FZoneGraphTrafficLaneData *Next : Lane.NextLanes)
    {
      if (Next == nullptr || !Next->TailVehicle.IsSet())
      {
        continue;
      }
      const FMassEntityView View(EM, Next->TailVehicle);
      if (const FTransformFragment *Tf = View.GetFragmentDataPtr<FTransformFragment>())
      {
        const double DistSq = FVector::DistSquared(Pos, Tf->GetTransform().GetLocation());
        if (DistSq < NearestSq)
        {
          NearestSq = DistSq;
          Nearest = Next->TailVehicle;
        }
      }
    }
    return Nearest;
  }

  /// Whether the stretch of the target lane a vehicle will occupy during a lane
  /// change is free: the Mass vehicles ahead and behind on it, CARLA vehicles and
  /// walkers, and pedestrians. MassTraffic's own test (CanVehicleLaneChangeToFitOnChosenLane)
  /// blocks every vehicle at speed 0.
  uint8 CheckTargetLane(const FRightOfWayWorld &W, const FMassEntityManager &EM,
                        const UMassTrafficSettings &Settings, const FLaneRegion &R, FMassEntityHandle Self,
                        FMassEntityHandle &OutBehind, FMassEntityHandle &OutAhead)
  {
    using namespace CarlaRightOfWay;
    OutBehind.Reset();
    OutAhead.Reset();
    const float Margin = 0.5f * static_cast<float>(Settings.MinimumDistanceToNextVehicleRange.X +
                                                   Settings.MinimumDistanceToNextVehicleRange.Y) +
                         100.0f;
    // Room before the lane start for the vehicle and its follower, and before the
    // lane end for the whole lane change.
    if (R.Dist - R.HalfLen - Margin < 0.0f || R.Lane->Length - R.Dist - R.HalfLen - R.Length < 0.0f)
    {
      return PassGeometry;
    }

    FLaneNeighbour Behind;
    FLaneNeighbour Ahead;
    int32 Walked = 0;
    bool bOverflow = false;
    R.Lane->ForEachVehicleOnLane(EM,
        [&](const FMassEntityView &View, FMassTrafficNextVehicleFragment &, FMassZoneGraphLaneLocationFragment &Loc) -> bool
        {
          if (++Walked > 200)
          {
            bOverflow = true;
            return false;
          }
          if (View.GetEntity() == Self)
          {
            return true;
          }
          FLaneNeighbour N;
          N.Entity = View.GetEntity();
          N.Dist = Loc.DistanceAlongLane;
          if (const FAgentRadiusFragment *Rad = View.GetFragmentDataPtr<FAgentRadiusFragment>())
          {
            N.HalfLen = Rad->Radius;
          }
          if (const FMassTrafficVehicleControlFragment *Ctl = View.GetFragmentDataPtr<FMassTrafficVehicleControlFragment>())
          {
            N.Speed = FMath::Max(0.0f, Ctl->Speed);
          }
          if (const FMassTrafficVehicleLaneChangeFragment *LC = View.GetFragmentDataPtr<FMassTrafficVehicleLaneChangeFragment>())
          {
            N.bChangingLane = LC->IsLaneChangeInProgress();
          }
          if (N.Dist <= R.Dist)
          {
            Behind = N; // the chain runs from the lane start, the last one is the nearest
            return true;
          }
          Ahead = N;
          return false;
        });
    // MassTraffic does not lane change next to a vehicle that is changing lanes.
    if (bOverflow || Behind.bChangingLane || Ahead.bChangingLane)
    {
      return PassTargetBusy;
    }
    const float Duration = R.Length / R.Speed;
    if (Behind.Entity.IsSet())
    {
      // The vehicle behind brakes for this one once it is next to it. It needs room
      // for the speed it has on this vehicle and a reaction time.
      const float Gap = (R.Dist - Behind.Dist) - Behind.HalfLen - R.HalfLen;
      if (Gap < Margin + FMath::Max(0.0f, Behind.Speed - R.Speed) * 1.5f)
      {
        return PassTargetBusy;
      }
    }
    if (Ahead.Entity.IsSet())
    {
      const float Gap = (Ahead.Dist - R.Dist) - Ahead.HalfLen - R.HalfLen;
      if (Gap < Margin + FMath::Max(0.0f, R.Speed - Ahead.Speed) * Duration)
      {
        return PassTargetBusy;
      }
    }
    OutBehind = Behind.Entity;
    OutAhead = Ahead.Entity;

    // CARLA agents and pedestrians that reach the stretch of lane the vehicle uses
    // while it changes lane. The agent's footprint is projected onto the lane and
    // swept along its velocity for the duration of the move.
    const float ZoneBegin = R.Dist - R.HalfLen - Margin;
    const float ZoneEnd = R.Dist + R.Length + R.HalfLen + Margin;
    const float Horizon = Duration + 1.0f;
    auto Occupies = [&](const FAgent &A) -> bool
    {
      if (FMath::Abs(A.Z - R.Z) > 400.0f)
      {
        return false;
      }
      FZoneGraphLaneLocation Loc;
      float DistSq = 0.0f;
      if (!UE::ZoneGraph::Query::FindNearestLocationOnLane(*R.Storage, R.Lane->LaneHandle, FVector(A.Pos.X, A.Pos.Y, A.Z),
                                                           1500.0f, Loc, DistSq) ||
          !Loc.IsValid())
      {
        return false;
      }
      FVector2D T(Loc.Tangent.X, Loc.Tangent.Y);
      if (!T.Normalize())
      {
        return false;
      }
      const FVector2D N(-T.Y, T.X);
      const double FT = FMath::Abs(A.Fwd | T);
      const double FN = FMath::Abs(A.Fwd | N);
      const float ExtentLat = static_cast<float>(FN * A.HalfLen + FT * A.HalfWid);
      const float ExtentAlong = static_cast<float>(FT * A.HalfLen + FN * A.HalfWid);
      if (FMath::Sqrt(DistSq) - ExtentLat >= R.HalfWid + 40.0f)
      {
        return false;
      }
      const float VAlong = static_cast<float>(A.Vel | T);
      const float Lo = Loc.DistanceAlongLane - ExtentAlong - FMath::Max(0.0f, -VAlong) * Horizon;
      const float Hi = Loc.DistanceAlongLane + ExtentAlong + FMath::Max(0.0f, VAlong) * Horizon;
      return Hi >= ZoneBegin && Lo <= ZoneEnd;
    };
    for (const FAgent &A : *W.CarlaAgents)
    {
      if (Occupies(A))
      {
        return PassCarlaOnTarget;
      }
    }
    FZoneGraphLaneLocation P0;
    FZoneGraphLaneLocation P1;
    if (UE::ZoneGraph::Query::CalculateLocationAlongLane(*R.Storage, R.Lane->LaneHandle, R.Dist, P0) &&
        UE::ZoneGraph::Query::CalculateLocationAlongLane(*R.Storage, R.Lane->LaneHandle, R.Dist + R.Length, P1))
    {
      FBox2D Box(ForceInit);
      Box += FVector2D(P0.Position.X, P0.Position.Y);
      Box += FVector2D(P1.Position.X, P1.Position.Y);
      Box = Box.ExpandBy(800.0);
      const FIntPoint C0 = GridCell(Box.Min);
      const FIntPoint C1 = GridCell(Box.Max);
      for (int32 X = C0.X; X <= C1.X; ++X)
      {
        for (int32 Y = C0.Y; Y <= C1.Y; ++Y)
        {
          if (const TArray<int32> *Cell = W.PedestrianGrid->Find(FIntPoint(X, Y)))
          {
            for (const int32 Idx : *Cell)
            {
              if (Occupies((*W.Pedestrians)[Idx]))
              {
                return PassCarlaOnTarget;
              }
            }
          }
        }
      }
    }
    return PassOk;
  }

  /// Moves the vehicle from Move.From to Move.To the way TryStartingNewLaneChange does
  /// after it has chosen the lane. Nothing changes unless every check passes, except
  /// that the lane change in progress is ended first when Move asks for it.
  uint8 ExecuteLaneMove(const FRightOfWayWorld &W, FMassEntityManager &EM, const FZoneGraphStorage &Storage,
                        const UMassTrafficSettings &Settings, const FVehicleFragments &V, float HalfLen,
                        float HalfWid, float Z, const FLaneMove &Move)
  {
    FZoneGraphTrafficLaneData &From = *Move.From;
    FZoneGraphTrafficLaneData &To = *Move.To;
    FMassZoneGraphLaneLocationFragment &Loc = *V.LaneLocation;
    if (Loc.LaneHandle != From.LaneHandle || From.LaneHandle.DataHandle != To.LaneHandle.DataHandle)
    {
      return PassGeometry;
    }
    float Dc = 0.0f;
    float Separation = 0.0f;
    FVector ToPos = FVector::ZeroVector;
    if (!LocateOnLane(Storage, From.LaneHandle, Loc.DistanceAlongLane, To.LaneHandle,
                      Settings.LaneChangeSearchDistanceScale, Dc, Separation, ToPos))
    {
      return PassGeometry;
    }
    const float MaxDist = To.Length - V.Radius->Radius;
    if (MaxDist <= 0.0f || Dc + Move.Progression > MaxDist)
    {
      return PassGeometry;
    }

    FLaneRegion Region;
    Region.Storage = &Storage;
    Region.Lane = &To;
    Region.Dist = Dc;
    Region.Length = Move.Progression;
    Region.HalfLen = HalfLen;
    Region.HalfWid = HalfWid;
    Region.Speed = FMath::Max(300.0f, V.Control->Speed);
    Region.Z = Z;
    FMassEntityHandle ToBehind;
    FMassEntityHandle ToAhead;
    if (const uint8 Block = CheckTargetLane(W, EM, Settings, Region, V.Entity, ToBehind, ToAhead); Block != PassOk)
    {
      return Block;
    }
    FMassEntityHandle FromBehind;
    FMassEntityHandle FromAhead;
    if (!FindNeighboursOnOwnLane(EM, From, V.Entity, *V.NextVehicle, FromBehind, FromAhead))
    {
      return PassGeometry;
    }

    // Fragments of the neighbours, with MassTraffic's checks against lane change links
    // that are full or neighbours that are changing lanes themselves.
    if (V.NextVehicle->NextVehicles_LaneChange.IsFull())
    {
      return PassTargetBusy;
    }
    FMassTrafficNextVehicleFragment *FromBehindNext = nullptr;
    if (FromBehind.IsSet())
    {
      const FMassEntityView View(EM, FromBehind);
      FromBehindNext = View.GetFragmentDataPtr<FMassTrafficNextVehicleFragment>();
      const FMassTrafficVehicleLaneChangeFragment *LC = View.GetFragmentDataPtr<FMassTrafficVehicleLaneChangeFragment>();
      if (FromBehindNext == nullptr || FromBehindNext->NextVehicles_LaneChange.IsFull() ||
          (LC != nullptr && LC->IsLaneChangeInProgress()))
      {
        return PassTargetBusy;
      }
    }
    if (FromAhead.IsSet())
    {
      const FMassEntityView View(EM, FromAhead);
      const FMassTrafficVehicleLaneChangeFragment *LC = View.GetFragmentDataPtr<FMassTrafficVehicleLaneChangeFragment>();
      if (LC != nullptr && LC->IsLaneChangeInProgress())
      {
        return PassTargetBusy;
      }
    }
    FMassTrafficNextVehicleFragment *ToBehindNext = nullptr;
    const FAgentRadiusFragment *ToBehindRadius = nullptr;
    const FMassZoneGraphLaneLocationFragment *ToBehindLoc = nullptr;
    FMassTrafficObstacleAvoidanceFragment *ToBehindAvoid = nullptr;
    if (ToBehind.IsSet())
    {
      const FMassEntityView View(EM, ToBehind);
      ToBehindNext = View.GetFragmentDataPtr<FMassTrafficNextVehicleFragment>();
      ToBehindRadius = View.GetFragmentDataPtr<FAgentRadiusFragment>();
      ToBehindLoc = View.GetFragmentDataPtr<FMassZoneGraphLaneLocationFragment>();
      ToBehindAvoid = View.GetFragmentDataPtr<FMassTrafficObstacleAvoidanceFragment>();
      if (ToBehindNext == nullptr || ToBehindRadius == nullptr || ToBehindLoc == nullptr || ToBehindAvoid == nullptr)
      {
        return PassGeometry;
      }
    }
    const FAgentRadiusFragment *ToAheadRadius = nullptr;
    const FMassZoneGraphLaneLocationFragment *ToAheadLoc = nullptr;
    if (ToAhead.IsSet())
    {
      const FMassEntityView View(EM, ToAhead);
      ToAheadRadius = View.GetFragmentDataPtr<FAgentRadiusFragment>();
      ToAheadLoc = View.GetFragmentDataPtr<FMassZoneGraphLaneLocationFragment>();
      if (ToAheadRadius == nullptr || ToAheadLoc == nullptr)
      {
        return PassGeometry;
      }
    }

    if (Move.bEndProgressionFirst)
    {
      V.LaneChange->EndLaneChangeProgression(*V.Lights, *V.NextVehicle, EM);
    }
    if (!UE::MassTraffic::TeleportVehicleToAnotherLane(
            V.Entity, From, *V.Control, *V.Radius, *V.RandomFraction, Loc, *V.NextVehicle, *V.Avoidance, To, Dc,
            FromBehind, FromBehindNext, FromAhead, ToBehind, ToBehindNext, ToBehindRadius, ToBehindLoc,
            ToBehindAvoid, ToAhead, ToAheadRadius, ToAheadLoc, Settings, EM))
    {
      return PassTeleport;
    }
    // Teleport links only to a vehicle on the target lane: look past its end, as
    // MassTraffic does.
    if (!V.NextVehicle->HasNextVehicle())
    {
      V.NextVehicle->SetNextVehicle(V.Entity, NearestTailOnNextLanes(EM, To, ToPos));
    }
    const bool bBegan = V.LaneChange->BeginLaneChangeProgression(
        Move.bToLeft ? EMassTrafficLaneChangeSide::IsLaneChangingToTheLeft
                     : EMassTrafficLaneChangeSide::IsLaneChangingToTheRight,
        Dc, Dc + Move.Progression, Move.StartOffset >= 0.0f ? Move.StartOffset : Separation, *V.Transform, *V.Lights,
        *V.NextVehicle, Loc, &From, &To, V.Entity, FromBehind, FromAhead, ToBehind, ToAhead, EM);
    if (!bBegan)
    {
      UE_LOG(LogCarlaCitySample, Warning,
             TEXT("CarlaMassRightOfWay: lane change progression of vehicle %d failed, it changed lanes at once"),
             V.Entity.Index);
    }
    // No further lane change on this lane, as for MassTraffic's transversing lane changes.
    V.LaneChange->bBlockAllLaneChangesUntilNextLane = true;
    return PassOk;
  }

  /// Changes a vehicle that waits behind a standing CARLA vehicle to an adjacent lane.
  /// ObstacleGap is the bumper gap to that vehicle. OutFromLane, OutToLane and
  /// OutProgression describe the lane change that started.
  uint8 TryPassStandingVehicle(const FRightOfWayWorld &W, FMassEntityManager &EM, UMassTrafficSubsystem &Traffic,
                               const FZoneGraphStorage &Storage, const UMassTrafficSettings &Settings,
                               const FVehicleFragments &V, float HalfLen, float HalfWid, float Z, float ObstacleGap,
                               int32 &OutFromLane, int32 &OutToLane, float &OutProgression)
  {
    FZoneGraphTrafficLaneData *Cur = Traffic.GetMutableTrafficLaneData(V.LaneLocation->LaneHandle);
    if (Cur == nullptr || (Cur->LeftLane == nullptr && Cur->RightLane == nullptr))
    {
      return PassNoLane;
    }
    if (!Cur->ConstData.bIsLaneChangingLane || !LaneAllowsLaneChange(*Cur) || Cur->NumVehiclesLaneChangingOntoLane != 0 ||
        V.Control->bCantStopAtLaneExit)
    {
      return PassLaneRule;
    }
    const float Progression = PassProgressionLength(V.Control->Speed);
    if (ObstacleGap < PassRequiredGap(Progression))
    {
      return PassGapShort;
    }
    FZoneGraphTrafficLaneData *Candidates[2] = {Cur->LeftLane, Cur->RightLane};
    if (Candidates[0] != nullptr && Candidates[1] != nullptr &&
        Candidates[1]->GetDownstreamFlowDensity() < Candidates[0]->GetDownstreamFlowDensity())
    {
      Swap(Candidates[0], Candidates[1]);
    }
    const float SpaceNeeded = UE::MassTraffic::GetSpaceTakenByVehicleOnLane(
        V.Radius->Radius, static_cast<float>(V.RandomFraction->RandomFraction), Settings.MinimumDistanceToNextVehicleRange);
    uint8 Result = PassNoLane;
    for (FZoneGraphTrafficLaneData *Cand : Candidates)
    {
      if (Cand == nullptr)
      {
        continue;
      }
      if (!LaneAllowsLaneChange(*Cand) || Cand->NumVehiclesLaneChangingOffOfLane != 0 ||
          Cand->NumVehiclesLaneChangingOntoLane != 0 || Cand->NextLanes.IsEmpty() ||
          Cand->SpaceAvailable <= SpaceNeeded ||
          !(Cand->ConstData.bIsTrunkLane || !V.Control->bRestrictedToTrunkLanesOnly))
      {
        Result = PassLaneRule;
        continue;
      }
      FLaneMove Move;
      Move.From = Cur;
      Move.To = Cand;
      Move.bToLeft = (Cand == Cur->LeftLane);
      Move.Progression = Progression;
      Result = ExecuteLaneMove(W, EM, Storage, Settings, V, HalfLen, HalfWid, Z, Move);
      if (Result == PassOk)
      {
        OutFromLane = Cur->LaneHandle.Index;
        OutToLane = Cand->LaneHandle.Index;
        OutProgression = Progression;
        return PassOk;
      }
    }
    return Result;
  }

  /// Takes a vehicle in the middle of a lane change back to the lane it left. The
  /// vehicle is already logically on the new lane, and ending the progression only
  /// removes the drawn offset, which moves the body onto the new lane at once. The
  /// return teleports it back and blends the body from where it is drawn now. Does
  /// nothing, and leaves the lane change running, if the old lane has no room.
  uint8 TryReturnToInitialLane(const FRightOfWayWorld &W, FMassEntityManager &EM, const FZoneGraphStorage &Storage,
                               const UMassTrafficSettings &Settings, const FVehicleFragments &V, float HalfLen,
                               float HalfWid, float Z)
  {
    FMassTrafficVehicleLaneChangeFragment &LC = *V.LaneChange;
    if (!LC.IsLaneChangeInProgress() || LC.TrafficLaneData_Initial == nullptr || LC.TrafficLaneData_Final == nullptr)
    {
      return PassGeometry;
    }
    // The drawn offset from the new lane centre is the lane separation times the
    // cubic spline of the remaining fraction; the body is the rest of the separation
    // away from the old lane centre.
    const float Dist =
        FMath::Clamp(V.LaneLocation->DistanceAlongLane, LC.DistanceAlongLane_Final_Begin, LC.DistanceAlongLane_Final_End);
    const float Remaining = FMath::Abs(LC.GetLaneChangeProgressionScale(Dist));
    FLaneMove Move;
    Move.From = LC.TrafficLaneData_Final;
    Move.To = LC.TrafficLaneData_Initial;
    Move.bToLeft = (LC.LaneChangeSide == EMassTrafficLaneChangeSide::IsLaneChangingToTheRight);
    Move.Progression = PassProgressionLength(V.Control->Speed);
    Move.StartOffset = static_cast<float>(LC.DistanceBetweenLanes_Begin) *
                       (1.0f - UE::MassTraffic::SimpleNormalizedCubicSpline(Remaining));
    Move.bEndProgressionFirst = true;
    return ExecuteLaneMove(W, EM, Storage, Settings, V, HalfLen, HalfWid, Z, Move);
  }

  template <typename KeyType>
  void ResetBuckets(TMap<KeyType, TArray<int32>> &Buckets)
  {
    int32 Used = 0;
    for (auto &Pair : Buckets)
    {
      Used += Pair.Value.IsEmpty() ? 0 : 1;
      Pair.Value.Reset();
    }
    // Keep the arrays' memory between frames, but drop cells that are no longer used.
    if (Buckets.Num() > 4 * Used + 4096)
    {
      Buckets.Empty();
    }
  }
}

/// Tables rebuilt every frame by the safety processor. Their memory is reused.
struct FCarlaSafetyScratch
{
  TArray<CarlaRightOfWay::FAgent> Pedestrians;
  TMap<FIntPoint, TArray<int32>> PedestrianGrid;
  TArray<FMassVehicleState> Vehicles;
  TMap<uint64, TArray<int32>> VehiclesOnLane;
  TMap<uint64, TArray<int32>> VehiclesBoundForLane;

  void Reset()
  {
    Pedestrians.Reset();
    Vehicles.Reset();
    ResetBuckets(PedestrianGrid);
    ResetBuckets(VehiclesOnLane);
    ResetBuckets(VehiclesBoundForLane);
  }
};

bool UCarlaMassTrafficSafetySubsystem::DoesSupportWorldType(const EWorldType::Type WorldType) const
{
    return WorldType == EWorldType::Game || WorldType == EWorldType::PIE;
}

void UCarlaMassTrafficSafetySubsystem::Deinitialize()
{
    if (RecycledRelocation::SweepWorld.Get() == GetWorld())
    {
        RecycledRelocation::Reset();
    }
    if (RecycledRelocation::Handle.IsValid())
    {
        FWorldDelegates::OnWorldPostActorTick.Remove(RecycledRelocation::Handle);
        RecycledRelocation::Handle.Reset();
    }
    CarlaVehicleFirstSeenTime.Reset();
    CarlaStanding.Reset();
    PassingUntil.Reset();
    PassRetryAt.Reset();
    StalledSecondsByEntity.Reset();
    ConflictCache.Reset();
    Super::Deinitialize();
}

void UCarlaMassTrafficSafetySubsystem::UpdateCarlaStanding(uint32 CarlaActorId, const FVector2D &Pos,
                                                           float SpeedCmS, double NowSeconds)
{
    FCarlaStandingState &State = CarlaStanding.FindOrAdd(CarlaActorId);
    if (State.Since < 0.0 || SpeedCmS > 50.0f ||
        FVector2D::DistSquared(Pos, State.Anchor) > FMath::Square(150.0))
    {
        State.Anchor = Pos;
        State.Since = NowSeconds;
    }
}

float UCarlaMassTrafficSafetySubsystem::GetCarlaStandingSeconds(uint32 CarlaActorId, double NowSeconds) const
{
    const FCarlaStandingState *State = CarlaStanding.Find(CarlaActorId);
    return (State != nullptr && State->Since >= 0.0) ? static_cast<float>(NowSeconds - State->Since) : 0.0f;
}

void UCarlaMassTrafficSafetySubsystem::BeginPassing(FMassEntityHandle Entity, double UntilSeconds)
{
    PassingUntil.Add(Entity, UntilSeconds);
}

bool UCarlaMassTrafficSafetySubsystem::IsPassing(FMassEntityHandle Entity, double NowSeconds) const
{
    const double *Until = PassingUntil.Find(Entity);
    return Until != nullptr && *Until > NowSeconds;
}

bool UCarlaMassTrafficSafetySubsystem::CanAttemptPass(FMassEntityHandle Entity, double NowSeconds) const
{
    const double *At = PassRetryAt.Find(Entity);
    return At == nullptr || *At <= NowSeconds;
}

void UCarlaMassTrafficSafetySubsystem::DeferPassAttempt(FMassEntityHandle Entity, double UntilSeconds)
{
    PassRetryAt.Add(Entity, UntilSeconds);
}

void UCarlaMassTrafficSafetySubsystem::PrunePassState(double NowSeconds)
{
    for (auto It = PassingUntil.CreateIterator(); It; ++It)
    {
        if (It.Value() <= NowSeconds)
        {
            It.RemoveCurrent();
        }
    }
    for (auto It = PassRetryAt.CreateIterator(); It; ++It)
    {
        if (It.Value() <= NowSeconds)
        {
            It.RemoveCurrent();
        }
    }
}

void UCarlaMassTrafficSafetySubsystem::ResetStopLines()
{
    StopPointsByIntersectionLane.Reset();
    StopLineSetbackCache.Reset();
}

void UCarlaMassTrafficSafetySubsystem::AddIntersectionLaneStopPoints(
    const FZoneGraphTrafficLaneData *IntersectionLane, const TArray<FVector> &Points)
{
    if (IntersectionLane == nullptr || Points.IsEmpty())
    {
        return;
    }
    TArray<FVector> &Stored = StopPointsByIntersectionLane.FindOrAdd(IntersectionLane);
    for (const FVector &P : Points)
    {
        Stored.AddUnique(P);
    }
    StopLineSetbackCache.Reset();
}

float UCarlaMassTrafficSafetySubsystem::GetStopLineSetbackCm(const FZoneGraphLaneHandle &Lane,
                                                             const FZoneGraphTrafficLaneData *NextLane,
                                                             const UZoneGraphSubsystem &ZoneGraph)
{
    const uint64 Key = (uint64(Lane.DataHandle.Index) << 32) | uint32(Lane.Index);
    if (const float *Cached = StopLineSetbackCache.Find(Key))
    {
        return *Cached;
    }
    float Result = -1.0f;
    const TArray<FVector> *Points = StopPointsByIntersectionLane.Find(NextLane);
    const FZoneGraphStorage *Storage = ZoneGraph.GetZoneGraphStorage(Lane.DataHandle);
    if (Points != nullptr && Storage != nullptr && Storage->Lanes.IsValidIndex(Lane.Index))
    {
        const FZoneLaneData &LaneData = Storage->Lanes[Lane.Index];
        const int32 Last = LaneData.PointsEnd - 1;
        if (Last > LaneData.PointsBegin && Storage->LanePoints.IsValidIndex(Last) &&
            Storage->LaneTangentVectors.IsValidIndex(Last))
        {
            const FVector End = Storage->LanePoints[Last];
            FVector Tan = Storage->LaneTangentVectors[Last];
            Tan.Z = 0.0;
            if (Tan.Normalize())
            {
                // The stop point of this lane lies on its centre line; others are a lane width away.
                double BestLat = 200.0;
                for (const FVector &P : *Points)
                {
                    const FVector D = End - P;
                    const double Along = D.X * Tan.X + D.Y * Tan.Y;
                    const double Lat = FMath::Abs(D.X * Tan.Y - D.Y * Tan.X);
                    if (Lat < BestLat && Along > -100.0 && Along < 800.0 && FMath::Abs(D.Z) < 400.0)
                    {
                        BestLat = Lat;
                        Result = static_cast<float>(FMath::Max(0.0, Along));
                    }
                }
            }
        }
    }
    StopLineSetbackCache.Add(Key, Result);
    return Result;
}

CarlaRightOfWay::FConflictCache &UCarlaMassTrafficSafetySubsystem::GetConflictCache()
{
    if (!ConflictCache.IsValid())
    {
        ConflictCache = MakeShared<CarlaRightOfWay::FConflictCache>();
    }
    return *ConflictCache;
}

double UCarlaMassTrafficSafetySubsystem::GetOrRecordVehicleSpawnTime(
    uint32 CarlaActorId,
    double NowSeconds)
{
    if (const double *Existing = CarlaVehicleFirstSeenTime.Find(CarlaActorId))
    {
        return *Existing;
    }
    CarlaVehicleFirstSeenTime.Add(CarlaActorId, NowSeconds);
    return NowSeconds;
}

void UCarlaMassTrafficSafetySubsystem::PruneCarlaVehicles(const TSet<uint32> &LiveIds)
{
    for (auto It = CarlaVehicleFirstSeenTime.CreateIterator(); It; ++It)
    {
        if (!LiveIds.Contains(It.Key()))
        {
            It.RemoveCurrent();
        }
    }
    for (auto It = CarlaStanding.CreateIterator(); It; ++It)
    {
        if (!LiveIds.Contains(It.Key()))
        {
            It.RemoveCurrent();
        }
    }
}

float UCarlaMassTrafficSafetySubsystem::AccumulateStallTime(
    FMassEntityHandle Entity,
    float DeltaSeconds,
    bool bStalledOrDamaged)
{
    if (!bStalledOrDamaged)
    {
        StalledSecondsByEntity.Remove(Entity);
        return 0.0f;
    }
    float &Acc = StalledSecondsByEntity.FindOrAdd(Entity, 0.0f);
    Acc += FMath::Max(0.0f, DeltaSeconds);
    return Acc;
}

void UCarlaMassTrafficSafetySubsystem::ClearEntityStall(FMassEntityHandle Entity)
{
    StalledSecondsByEntity.Remove(Entity);
}

UCarlaMassTrafficSafetyProcessor::UCarlaMassTrafficSafetyProcessor()
    : TrafficVehicleQuery(*this), ParkedVehicleQuery(*this), CrowdQuery(*this)
{
    ExecutionFlags = static_cast<int32>(EProcessorExecutionFlags::All);
    ProcessingPhase = EMassProcessingPhase::PrePhysics;
    bRequiresGameThreadExecution = true;
    ExecutionOrder.ExecuteAfter.Add(UE::MassTraffic::ProcessorGroupNames::PreVehicleBehavior);
    ExecutionOrder.ExecuteBefore.Add(UE::MassTraffic::ProcessorGroupNames::VehicleBehavior);
}

void UCarlaMassTrafficSafetyProcessor::ConfigureQueries(
    const TSharedRef<FMassEntityManager> &EntityManager)
{
    TrafficVehicleQuery.AddTagRequirement<FMassTrafficVehicleTag>(EMassFragmentPresence::All);
    TrafficVehicleQuery.AddRequirement<FTransformFragment>(EMassFragmentAccess::ReadOnly);
    TrafficVehicleQuery.AddRequirement<FMassTrafficVehicleControlFragment>(EMassFragmentAccess::ReadWrite);
    TrafficVehicleQuery.AddRequirement<FMassTrafficObstacleAvoidanceFragment>(EMassFragmentAccess::ReadWrite);
    TrafficVehicleQuery.AddConstSharedRequirement<FMassTrafficVehicleSimulationParameters>(
        EMassFragmentPresence::Optional);
    // Written by a lane change around a standing CARLA vehicle.
    TrafficVehicleQuery.AddRequirement<FMassZoneGraphLaneLocationFragment>(
        EMassFragmentAccess::ReadWrite, EMassFragmentPresence::Optional);
    TrafficVehicleQuery.AddRequirement<FMassTrafficRandomFractionFragment>(
        EMassFragmentAccess::ReadOnly, EMassFragmentPresence::Optional);
    TrafficVehicleQuery.AddRequirement<FAgentRadiusFragment>(
        EMassFragmentAccess::ReadOnly, EMassFragmentPresence::Optional);
    TrafficVehicleQuery.AddRequirement<FMassTrafficVehicleLaneChangeFragment>(
        EMassFragmentAccess::ReadWrite, EMassFragmentPresence::Optional);
    TrafficVehicleQuery.AddRequirement<FMassTrafficVehicleLightsFragment>(
        EMassFragmentAccess::ReadWrite, EMassFragmentPresence::Optional);
    TrafficVehicleQuery.AddRequirement<FMassTrafficNextVehicleFragment>(
        EMassFragmentAccess::ReadWrite, EMassFragmentPresence::Optional);
    TrafficVehicleQuery.AddRequirement<FMassTrafficVehicleDamageFragment>(
        EMassFragmentAccess::ReadOnly, EMassFragmentPresence::Optional);
    TrafficVehicleQuery.AddRequirement<FMassActorFragment>(
        EMassFragmentAccess::ReadWrite, EMassFragmentPresence::Optional);
    TrafficVehicleQuery.AddRequirement<FMassRepresentationFragment>(
        EMassFragmentAccess::ReadWrite, EMassFragmentPresence::Optional);
    TrafficVehicleQuery.AddRequirement<FMassRepresentationLODFragment>(
        EMassFragmentAccess::ReadWrite, EMassFragmentPresence::Optional);
    TrafficVehicleQuery.AddChunkRequirement<FMassSimulationVariableTickChunkFragment>(
        EMassFragmentAccess::ReadOnly, EMassFragmentPresence::Optional);

    ParkedVehicleQuery.AddTagRequirement<FMassTrafficParkedVehicleTag>(EMassFragmentPresence::All);
    ParkedVehicleQuery.AddRequirement<FTransformFragment>(EMassFragmentAccess::ReadOnly);
    ParkedVehicleQuery.AddRequirement<FMassActorFragment>(
        EMassFragmentAccess::ReadWrite, EMassFragmentPresence::Optional);
    ParkedVehicleQuery.AddRequirement<FMassRepresentationFragment>(
        EMassFragmentAccess::ReadWrite, EMassFragmentPresence::Optional);
    ParkedVehicleQuery.AddRequirement<FMassRepresentationLODFragment>(
        EMassFragmentAccess::ReadWrite, EMassFragmentPresence::Optional);

    CrowdQuery.AddTagRequirement<FMassCrowdTag>(EMassFragmentPresence::All);
    CrowdQuery.AddRequirement<FTransformFragment>(EMassFragmentAccess::ReadOnly);
    CrowdQuery.AddRequirement<FMassVelocityFragment>(
        EMassFragmentAccess::ReadOnly, EMassFragmentPresence::Optional);
    CrowdQuery.AddRequirement<FAgentRadiusFragment>(
        EMassFragmentAccess::ReadOnly, EMassFragmentPresence::Optional);
}

void UCarlaMassTrafficSafetyProcessor::Execute(FMassEntityManager &EntityManager,
                                               FMassExecutionContext &Context)
{
    using namespace CarlaRightOfWay;
    // Game thread (bRequiresGameThreadExecution). Re-registers after a world's Deinitialize removed it.
    if (!RecycledRelocation::Handle.IsValid())
    {
        RecycledRelocation::Handle =
            FWorldDelegates::OnWorldPostActorTick.AddStatic(&RecycledRelocation::AfterActorTick);
    }
    if (CVarCarlaMassTrafficSafety.GetValueOnGameThread() == 0)
    {
        return;
    }

    UWorld *World = GetWorld();
    if (World == nullptr)
    {
        return;
    }
    UCarlaMassTrafficSafetySubsystem *SafetySub =
        World->GetSubsystem<UCarlaMassTrafficSafetySubsystem>();
    const UCarlaEpisode *Episode = UCarlaStatics::GetCurrentEpisode(World);
    if (SafetySub == nullptr || Episode == nullptr)
    {
        return;
    }

    const double StartSeconds = FPlatformTime::Seconds();
    UMassRepresentationSubsystem *RepSub = World->GetSubsystem<UMassRepresentationSubsystem>();
    const double Now = World->GetTimeSeconds();
    const float Dt = Context.GetDeltaTimeSeconds();
    SafetySub->PrunePassState(Now);

    TArray<FActiveCarlaVehicle> CarlaVehicles;
    TArray<FAgent> CarlaAgents;
    TArray<FVector2D> InterestCentres;
    TSet<uint32> LiveCarlaIds;
    bool bAnyNewlySpawned = false;

    for (const auto &Pair : Episode->GetActorRegistry())
    {
        const FCarlaActor *View = Pair.Value.Get();
        if (View == nullptr || View->IsDormant())
        {
            continue;
        }
        const FCarlaActor::ActorType Type = View->GetActorType();
        if (Type != FCarlaActor::ActorType::Vehicle && Type != FCarlaActor::ActorType::Walker)
        {
            continue;
        }
        const AActor *Actor = View->GetActor();
        if (!IsValid(Actor))
        {
            continue;
        }

        FVector Fwd = Actor->GetActorForwardVector();
        Fwd.Z = 0.0;
        if (!Fwd.Normalize())
        {
            Fwd = FVector::ForwardVector;
        }
        const FVector Vel = Actor->GetVelocity();
        const FActorInfo *Info = View->GetActorInfo();
        FVector Centre = Actor->GetActorLocation();
        if (Info != nullptr)
        {
            Centre += Actor->GetActorQuat().RotateVector(Info->BoundingBox.Origin) * FVector(1.0, 1.0, 0.0);
        }

        FAgent Agent;
        Agent.Pos = FVector2D(Centre.X, Centre.Y);
        Agent.Fwd = FVector2D(Fwd.X, Fwd.Y);
        Agent.Vel = FVector2D(Vel.X, Vel.Y);
        Agent.Z = static_cast<float>(Centre.Z);
        Agent.Speed = static_cast<float>(Vel.Size2D());
        Agent.Id = View->GetActorId();
        InterestCentres.Add(Agent.Pos);

        if (Type == FCarlaActor::ActorType::Walker)
        {
            const float Rad = Info != nullptr
                                  ? FMath::Clamp(static_cast<float>(FMath::Max(Info->BoundingBox.Extent.X,
                                                                               Info->BoundingBox.Extent.Y)),
                                                 20.0f, 80.0f)
                                  : 35.0f;
            Agent.HalfLen = Agent.HalfWid = Rad;
            Agent.Kind = EAgentKind::CarlaWalker;
            CarlaAgents.Add(Agent);
            continue;
        }

        const uint32 Id = View->GetActorId();
        LiveCarlaIds.Add(Id);
        SafetySub->UpdateCarlaStanding(Id, Agent.Pos, Agent.Speed, Now);
        const double FirstSeen = SafetySub->GetOrRecordVehicleSpawnTime(Id, Now);
        const bool bNewSpawn = (Now - FirstSeen) <= 2.5;
        bAnyNewlySpawned |= bNewSpawn;

        float HalfLen = 245.0f;
        float HalfWid = 105.0f;
        if (Info != nullptr)
        {
            if (Info->BoundingBox.Extent.X > 40.0f)
            {
                HalfLen = Info->BoundingBox.Extent.X;
            }
            if (Info->BoundingBox.Extent.Y > 30.0f)
            {
                HalfWid = Info->BoundingBox.Extent.Y;
            }
        }
        Agent.HalfLen = HalfLen;
        Agent.HalfWid = HalfWid;
        Agent.Kind = EAgentKind::CarlaVehicle;
        if (const UPrimitiveComponent *Body = Cast<UPrimitiveComponent>(Actor->GetRootComponent()))
        {
            if (Body->IsSimulatingPhysics())
            {
                Agent.YawRate = static_cast<float>(Body->GetPhysicsAngularVelocityInRadians().Z);
            }
        }
        CarlaAgents.Add(Agent);

        CarlaVehicles.Add(FActiveCarlaVehicle{
            Id,
            Actor->GetActorLocation(),
            Fwd,
            FVector(-Fwd.Y, Fwd.X, 0.0),
            Vel,
            Agent.Speed,
            HalfLen,
            HalfWid,
            bNewSpawn});
    }
    SafetySub->PruneCarlaVehicles(LiveCarlaIds);
    if (const APawn *Spectator = Episode->GetSpectatorPawn())
    {
        const FVector S = Spectator->GetActorLocation();
        InterestCentres.Add(FVector2D(S.X, S.Y));
    }

    // Clear parked Mass vehicles overlapping newly spawned CARLA vehicles.
    if (bAnyNewlySpawned)
    {
        ParkedVehicleQuery.ForEachEntityChunk(Context,
            [&CarlaVehicles, RepSub](FMassExecutionContext &ChunkCtx)
            {
                const int32 Num = ChunkCtx.GetNumEntities();
                const TConstArrayView<FTransformFragment> Transforms =
                    ChunkCtx.GetFragmentView<FTransformFragment>();
                const TArrayView<FMassActorFragment> Actors =
                    ChunkCtx.GetMutableFragmentView<FMassActorFragment>();
                const TArrayView<FMassRepresentationFragment> Reps =
                    ChunkCtx.GetMutableFragmentView<FMassRepresentationFragment>();
                const TArrayView<FMassRepresentationLODFragment> RepLODs =
                    ChunkCtx.GetMutableFragmentView<FMassRepresentationLODFragment>();
                const bool bHasActor = Actors.Num() == Num && Reps.Num() == Num;
                const bool bHasRepLOD = RepLODs.Num() == Num;

                for (int32 i = 0; i < Num; ++i)
                {
                    const FVector PPos = Transforms[i].GetTransform().GetLocation();
                    bool bOverlapsSpawn = false;
                    for (const FActiveCarlaVehicle &CV : CarlaVehicles)
                    {
                        if (!CV.bNewlySpawned || FMath::Abs(PPos.Z - CV.Pos.Z) > 350.0)
                        {
                            continue;
                        }
                        const FVector Rel = PPos - CV.Pos;
                        const double Along = FMath::Abs(Rel.X * CV.Fwd2D.X + Rel.Y * CV.Fwd2D.Y);
                        const double Lat = FMath::Abs(Rel.X * CV.Right2D.X + Rel.Y * CV.Right2D.Y);
                        if (Along < CV.HalfLengthCm + 300.0 && Lat < CV.HalfWidthCm + 140.0)
                        {
                            bOverlapsSpawn = true;
                            break;
                        }
                    }
                    if (bOverlapsSpawn)
                    {
                        const FMassEntityHandle Entity = ChunkCtx.GetEntity(i);
                        if (bHasActor && RepSub != nullptr && Actors[i].IsValid())
                        {
                            UMassRepresentationActorManagement::ReleaseAnyActorOrCancelAnySpawning(
                                *RepSub, Entity, Actors[i], Reps[i]);
                        }
                        if (bHasActor)
                        {
                            Reps[i].CurrentRepresentation = EMassRepresentationType::None;
                        }
                        if (bHasRepLOD)
                        {
                            RepLODs[i].LOD = EMassLOD::Off;
                        }
                        ChunkCtx.Defer().DestroyEntity(Entity);
                    }
                }
            });
    }

    // Right-of-way inputs: pedestrians and every simulated Mass vehicle, or only
    // those near a CARLA agent or the spectator when RightOfWayRadius is positive.
    const UMassTrafficSettings *TrafficSettings = GetDefault<UMassTrafficSettings>();
    const UZoneGraphSubsystem *ZoneGraphSub = World->GetSubsystem<UZoneGraphSubsystem>();
    UMassTrafficSubsystem *TrafficSub = World->GetSubsystem<UMassTrafficSubsystem>();
    const float RadiusMetres = EffectiveRightOfWayRadius();
    const bool bUnlimitedRadius = RadiusMetres <= 0.0f;
    const bool bRightOfWay = CVarCarlaMassRightOfWay.GetValueOnGameThread() != 0 &&
                             (bUnlimitedRadius || !InterestCentres.IsEmpty()) && ZoneGraphSub != nullptr &&
                             TrafficSub != nullptr && TrafficSettings != nullptr;
    const bool bStopAtCarlaLine =
        CVarCarlaMassStopAtCarlaStopLine.GetValueOnGameThread() != 0 && ZoneGraphSub != nullptr;
    const double InterestRadius = bUnlimitedRadius ? 0.0 : static_cast<double>(RadiusMetres) * 100.0;
    // Passing a standing CARLA vehicle uses the right-of-way decision and MassTraffic's lane changing.
    const float PassSeconds = CVarCarlaMassPassStandingCarlaSeconds.GetValueOnGameThread();
    const bool bPassEnabled = PassSeconds > 0.0f && bRightOfWay && TrafficSettings != nullptr &&
                              TrafficSettings->LaneChangeMode == EMassTrafficLaneChangeMode::On;
    auto NearInterest = [&InterestCentres, InterestRadius, bUnlimitedRadius](const FVector2D &P, double Extra)
    {
        if (bUnlimitedRadius)
        {
            return true;
        }
        const double Limit = FMath::Square(InterestRadius + Extra);
        for (const FVector2D &C : InterestCentres)
        {
            if (FVector2D::DistSquared(P, C) <= Limit)
            {
                return true;
            }
        }
        return false;
    };

    if (!Scratch.IsValid())
    {
        Scratch = MakeShared<FCarlaSafetyScratch>();
    }
    Scratch->Reset();
    TArray<FAgent> &Pedestrians = Scratch->Pedestrians;
    TMap<FIntPoint, TArray<int32>> &PedestrianGrid = Scratch->PedestrianGrid;
    TArray<FMassVehicleState> &Vehicles = Scratch->Vehicles;
    TMap<uint64, TArray<int32>> &VehiclesOnLane = Scratch->VehiclesOnLane;
    TMap<uint64, TArray<int32>> &VehiclesBoundForLane = Scratch->VehiclesBoundForLane;
    if (bRightOfWay)
    {
        CrowdQuery.ForEachEntityChunk(Context,
            [&](FMassExecutionContext &ChunkCtx)
            {
                const int32 Num = ChunkCtx.GetNumEntities();
                const TConstArrayView<FTransformFragment> Transforms =
                    ChunkCtx.GetFragmentView<FTransformFragment>();
                const TConstArrayView<FMassVelocityFragment> Velocities =
                    ChunkCtx.GetFragmentView<FMassVelocityFragment>();
                const TConstArrayView<FAgentRadiusFragment> Radii =
                    ChunkCtx.GetFragmentView<FAgentRadiusFragment>();
                for (int32 i = 0; i < Num; ++i)
                {
                    const FVector P = Transforms[i].GetTransform().GetLocation();
                    const FVector2D P2(P.X, P.Y);
                    if (!NearInterest(P2, 10000.0))
                    {
                        continue;
                    }
                    FAgent Ped;
                    Ped.Pos = P2;
                    Ped.Z = static_cast<float>(P.Z);
                    if (Velocities.Num() == Num)
                    {
                        const FVector &Vel = Velocities[i].Value;
                        Ped.Vel = FVector2D(Vel.X, Vel.Y);
                        Ped.Speed = static_cast<float>(Ped.Vel.Size());
                        if (Ped.Speed > 10.0f)
                        {
                            Ped.Fwd = Ped.Vel / Ped.Speed;
                        }
                    }
                    Ped.HalfLen = Ped.HalfWid =
                        Radii.Num() == Num ? FMath::Clamp(Radii[i].Radius, 20.0f, 60.0f) : 35.0f;
                    Ped.Kind = EAgentKind::MassPedestrian;
                    PedestrianGrid.FindOrAdd(GridCell(P2)).Add(Pedestrians.Add(Ped));
                }
            });

        TrafficVehicleQuery.ForEachEntityChunk(Context,
            [&](FMassExecutionContext &ChunkCtx)
            {
                const int32 Num = ChunkCtx.GetNumEntities();
                const TConstArrayView<FTransformFragment> Transforms =
                    ChunkCtx.GetFragmentView<FTransformFragment>();
                const TConstArrayView<FMassTrafficVehicleControlFragment> Controls =
                    ChunkCtx.GetFragmentView<FMassTrafficVehicleControlFragment>();
                const TConstArrayView<FMassZoneGraphLaneLocationFragment> Lanes =
                    ChunkCtx.GetFragmentView<FMassZoneGraphLaneLocationFragment>();
                const TConstArrayView<FAgentRadiusFragment> Radii =
                    ChunkCtx.GetFragmentView<FAgentRadiusFragment>();
                const FMassTrafficVehicleSimulationParameters *SimParams =
                    ChunkCtx.GetConstSharedFragmentPtr<FMassTrafficVehicleSimulationParameters>();
                if (Lanes.Num() != Num)
                {
                    return;
                }
                for (int32 i = 0; i < Num; ++i)
                {
                    const FVector P = Transforms[i].GetTransform().GetLocation();
                    const FVector2D P2(P.X, P.Y);
                    if (!Lanes[i].LaneHandle.IsValid() || !NearInterest(P2, 15000.0))
                    {
                        continue;
                    }
                    FMassVehicleState S;
                    S.Entity = ChunkCtx.GetEntity(i);
                    S.Pos = P2;
                    S.Z = static_cast<float>(P.Z);
                    VehicleDimensions(SimParams, Radii.Num() == Num ? Radii[i].Radius : 240.0f, S.HalfLen,
                                      S.HalfWid);
                    S.Speed = FMath::Max(0.0f, Controls[i].Speed);
                    S.SpeedLimit = Controls[i].CurrentLaneConstData.SpeedLimit;
                    S.DataHandle = Lanes[i].LaneHandle.DataHandle;
                    S.LaneIndex = Lanes[i].LaneHandle.Index;
                    S.DistAlong = Lanes[i].DistanceAlongLane;
                    S.LaneLength = Lanes[i].LaneLength;
                    S.NextLane = Controls[i].NextLane;
                    const int32 Idx = Vehicles.Add(S);
                    VehiclesOnLane.FindOrAdd(LaneKey(S.DataHandle, S.LaneIndex)).Add(Idx);
                    if (S.NextLane != nullptr)
                    {
                        VehiclesBoundForLane.FindOrAdd(LaneKey(S.DataHandle, S.NextLane->LaneHandle.Index)).Add(Idx);
                    }
                }
            });
    }

    FRightOfWayWorld RoW;
    RoW.CarlaAgents = &CarlaAgents;
    RoW.Pedestrians = &Pedestrians;
    RoW.PedestrianGrid = &PedestrianGrid;
    RoW.Vehicles = &Vehicles;
    RoW.VehiclesOnLane = &VehiclesOnLane;
    RoW.VehiclesBoundForLane = &VehiclesBoundForLane;
    RoW.ZoneGraph = ZoneGraphSub;
    RoW.Traffic = TrafficSub;
    RoW.Conflicts = &SafetySub->GetConflictCache();
    RoW.Accel = TrafficSettings != nullptr ? TrafficSettings->Acceleration : 300.0f;
    RoW.bStageForPass = bPassEnabled;
    const FVector2D MinObstacleGapRange = TrafficSettings != nullptr
                                              ? TrafficSettings->MinimumDistanceToObstacleRange
                                              : FVector2D(80.0, 300.0);
    const FVector2D BrakingTimeRange = TrafficSettings != nullptr
                                           ? TrafficSettings->ObstacleAvoidanceBrakingTimeRange
                                           : FVector2D(1.5, 3.0);
    const int32 DebugLevel = CVarCarlaMassRightOfWayDebug.GetValueOnGameThread();
    const float HeldMidLaneLimit = CVarCarlaMassRecycleHeldMidLane.GetValueOnGameThread();
    const double EpisodeTime = Episode->GetElapsedGameTime();
    if (DebugLevel < 2 || SafetySub->DebugLastYield.Num() > 20000)
    {
        SafetySub->DebugLastYield.Reset();
    }
    FPath PathScratch;
    FOccupancy OccupancyScratch;

    TrafficVehicleQuery.ForEachEntityChunk(Context,
        [&](FMassExecutionContext &ChunkCtx)
        {
            const int32 Num = ChunkCtx.GetNumEntities();
            const TConstArrayView<FTransformFragment> Transforms =
                ChunkCtx.GetFragmentView<FTransformFragment>();
            const TArrayView<FMassTrafficVehicleControlFragment> Controls =
                ChunkCtx.GetMutableFragmentView<FMassTrafficVehicleControlFragment>();
            const TArrayView<FMassTrafficObstacleAvoidanceFragment> Avoidances =
                ChunkCtx.GetMutableFragmentView<FMassTrafficObstacleAvoidanceFragment>();
            const TArrayView<FMassZoneGraphLaneLocationFragment> Lanes =
                ChunkCtx.GetMutableFragmentView<FMassZoneGraphLaneLocationFragment>();
            const TConstArrayView<FMassTrafficRandomFractionFragment> RandomFractions =
                ChunkCtx.GetFragmentView<FMassTrafficRandomFractionFragment>();
            const TConstArrayView<FAgentRadiusFragment> Radii =
                ChunkCtx.GetFragmentView<FAgentRadiusFragment>();
            const TArrayView<FMassTrafficVehicleLaneChangeFragment> LaneChanges =
                ChunkCtx.GetMutableFragmentView<FMassTrafficVehicleLaneChangeFragment>();
            const TArrayView<FMassTrafficVehicleLightsFragment> Lights =
                ChunkCtx.GetMutableFragmentView<FMassTrafficVehicleLightsFragment>();
            const TArrayView<FMassTrafficNextVehicleFragment> NextVehicles =
                ChunkCtx.GetMutableFragmentView<FMassTrafficNextVehicleFragment>();
            const TConstArrayView<FMassTrafficVehicleDamageFragment> Damages =
                ChunkCtx.GetFragmentView<FMassTrafficVehicleDamageFragment>();
            const TArrayView<FMassActorFragment> Actors =
                ChunkCtx.GetMutableFragmentView<FMassActorFragment>();
            const TArrayView<FMassRepresentationFragment> Reps =
                ChunkCtx.GetMutableFragmentView<FMassRepresentationFragment>();
            const TArrayView<FMassRepresentationLODFragment> RepLODs =
                ChunkCtx.GetMutableFragmentView<FMassRepresentationLODFragment>();

            const bool bHasRadius = Radii.Num() == Num;
            const FMassTrafficVehicleSimulationParameters *SimParams =
                ChunkCtx.GetConstSharedFragmentPtr<FMassTrafficVehicleSimulationParameters>();
            const bool bHasLaneChange =
                LaneChanges.Num() == Num && Lights.Num() == Num && NextVehicles.Num() == Num;
            const bool bHasDamage = Damages.Num() == Num;
            const bool bHasActor = Actors.Num() == Num && Reps.Num() == Num;
            const bool bHasRepLOD = RepLODs.Num() == Num;
            // DistanceToNext is rebuilt only when the chunk ticks; writing it on
            // other frames would leave a stale stop for the next tick.
            const bool bChunkTicks = FMassSimulationVariableTickChunkFragment::ShouldTickChunkThisFrame(ChunkCtx);
            const bool bCheckRightOfWay = bRightOfWay && Lanes.Num() == Num && bChunkTicks;
            const bool bCheckStopLine = bStopAtCarlaLine && Lanes.Num() == Num && bChunkTicks;
            // A lane change needs the lane location and the radius and random fraction that
            // MassTraffic's lane change functions take.
            const bool bCanChangeLane = bHasLaneChange && Lanes.Num() == Num && bHasRadius &&
                                        RandomFractions.Num() == Num && TrafficSub != nullptr &&
                                        TrafficSettings != nullptr && ZoneGraphSub != nullptr;
            auto MakeFragments = [&](int32 Idx, FMassEntityHandle Entity)
            {
                FVehicleFragments Fragments;
                Fragments.Entity = Entity;
                Fragments.Transform = &Transforms[Idx];
                Fragments.Control = &Controls[Idx];
                Fragments.Radius = &Radii[Idx];
                Fragments.RandomFraction = &RandomFractions[Idx];
                Fragments.LaneLocation = &Lanes[Idx];
                Fragments.NextVehicle = &NextVehicles[Idx];
                Fragments.Avoidance = &Avoidances[Idx];
                Fragments.Lights = &Lights[Idx];
                Fragments.LaneChange = &LaneChanges[Idx];
                return Fragments;
            };

            // CarlaMassRecycle also returns a lane reservation held through
            // bCantStopAtLaneExit. The Overseer never relocates a vehicle that
            // still holds one, and its junction lane stays reserved.
            auto RecycleVehicle = [&](int32 Idx, FMassEntityHandle Entity)
            {
                CarlaMassRecycle::PrepareTrafficVehicleForRecycle(Entity, Controls[Idx],
                    bHasActor ? &Actors[Idx] : nullptr, bHasActor ? &Reps[Idx] : nullptr,
                    bHasRepLOD ? &RepLODs[Idx] : nullptr, RepSub);
                SafetySub->ClearEntityStall(Entity);
                ChunkCtx.Defer().SwapTags<FMassTrafficVehicleTag, FMassTrafficRecyclableVehicleTag>(Entity);
            };

            for (int32 i = 0; i < Num; ++i)
            {
                const FMassEntityHandle Entity = ChunkCtx.GetEntity(i);
                const FTransform &MTf = Transforms[i].GetTransform();
                const FVector MPos = MTf.GetLocation();
                FVector MFwd = MTf.GetRotation().GetForwardVector();
                MFwd.Z = 0.0;
                if (!MFwd.Normalize())
                {
                    MFwd = FVector::ForwardVector;
                }

                FMassTrafficVehicleControlFragment &Ctrl = Controls[i];
                FMassTrafficObstacleAvoidanceFragment &Avoid = Avoidances[i];
                const float MassRadius = bHasRadius ? FMath::Max(160.0f, Radii[i].Radius) : 240.0f;
                const float MassSpeed = FMath::Max(0.0f, Ctrl.Speed);

                // 1. Right of way along the vehicle's own path.
                bool bWaitingForRightOfWay = false;
                uint8 RowReason = YieldNone;
                bool bPassCandidate = false;
                uint32 PassCarlaId = 0;
                float PassObstacleGap = 0.0f;
                const FVector2D MPos2D(MPos.X, MPos.Y);
                if (bCheckRightOfWay && Lanes[i].LaneHandle.IsValid() && NearInterest(MPos2D, 0.0))
                {
                    FMassVehicleState Self;
                    Self.Entity = Entity;
                    Self.Pos = MPos2D;
                    Self.Z = static_cast<float>(MPos.Z);
                    VehicleDimensions(SimParams, MassRadius, Self.HalfLen, Self.HalfWid);
                    Self.Speed = MassSpeed;
                    Self.SpeedLimit = Ctrl.CurrentLaneConstData.SpeedLimit;
                    Self.DataHandle = Lanes[i].LaneHandle.DataHandle;
                    Self.LaneIndex = Lanes[i].LaneHandle.Index;
                    Self.DistAlong = Lanes[i].DistanceAlongLane;
                    Self.LaneLength = Lanes[i].LaneLength;
                    Self.NextLane = Ctrl.NextLane;
                    const FYieldDecision Decision = DecideRightOfWay(
                        RoW, Self, FVector2D(MFwd.X, MFwd.Y), PathScratch, OccupancyScratch);
                    ++SafetySub->CheckedVehicles;
                    RowReason = Decision.Reason;
                    if (Decision.Reason != YieldNone)
                    {
                        const float RandomFraction =
                            RandomFractions.Num() == Num ? float(RandomFractions[i].RandomFraction) : 0.5f;
                        if (Decision.FollowGap < TNumericLimits<float>::Max())
                        {
                            // Follow it as MassTraffic follows the vehicle ahead.
                            Avoid.DistanceToNext =
                                FMath::Min(Avoid.DistanceToNext, FMath::Max(0.0f, Decision.FollowGap));
                        }
                        if (Decision.StopS < TNumericLimits<float>::Max())
                        {
                            // MassTraffic's obstacle braking brakes at a constant rate from
                            // BrakingTime x SpeedLimit away and stops at its minimum obstacle
                            // gap, so adding that gap stops the centre at StopS. Its
                            // next-vehicle braking starts later and harder, and vehicles
                            // stopped on it ran into standing CARLA cars.
                            const float MinObstacleGap =
                                FMath::Lerp(static_cast<float>(MinObstacleGapRange.X),
                                            static_cast<float>(MinObstacleGapRange.Y), RandomFraction);
                            const float BrakingTime =
                                FMath::Lerp(static_cast<float>(BrakingTimeRange.X),
                                            static_cast<float>(BrakingTimeRange.Y), RandomFraction);
                            const float Distance = FMath::Max(0.0f, Decision.StopS) + MinObstacleGap;
                            if (Distance < Avoid.DistanceToCollidingObstacle ||
                                Avoid.TimeToCollidingObstacle >= BrakingTime)
                            {
                                Avoid.DistanceToCollidingObstacle = Distance;
                                Avoid.TimeToCollidingObstacle = 0.0f;
                            }
                        }
                        bWaitingForRightOfWay = Decision.bWaiting;
                        ++SafetySub->YieldCounts[Decision.Reason];
                        // Held by a CARLA vehicle that stands in this vehicle's path.
                        if (bPassEnabled && bCanChangeLane && Decision.Reason == YieldCarlaInPath &&
                            !Decision.bWaiting && Decision.bAgentIsCarlaVehicle && Decision.AgentId != 0 &&
                            Decision.ObstacleGap >= 0.0f &&
                            SafetySub->GetCarlaStandingSeconds(Decision.AgentId, Now) >= PassSeconds)
                        {
                            bPassCandidate = true;
                            PassCarlaId = Decision.AgentId;
                            PassObstacleGap = Decision.ObstacleGap;
                        }
                    }
                    if (DebugLevel >= 2)
                    {
                        const uint8 *Last = SafetySub->DebugLastYield.Find(Entity);
                        const uint8 LastReason = Last != nullptr ? *Last : static_cast<uint8>(YieldNone);
                        if (LastReason != Decision.Reason)
                        {
                            const bool bStop = Decision.StopS < TNumericLimits<float>::Max();
                            const bool bFollow = Decision.FollowGap < TNumericLimits<float>::Max();
                            UE_LOG(LogCarlaCitySample, Log,
                                   TEXT("CarlaMassRightOfWay: t=%.2f vehicle %d at (%.2f, %.2f) yaw %.1f v %.2f: "
                                        "%s -> %s, stop %.2f m, follow gap %.2f m, agent at (%.2f, %.2f) v %.2f"),
                                   EpisodeTime, Entity.Index, MPos.X / 100.0, MPos.Y / 100.0,
                                   MTf.Rotator().Yaw, MassSpeed / 100.0f, YieldReasonName(LastReason),
                                   YieldReasonName(Decision.Reason), bStop ? Decision.StopS / 100.0f : -1.0f,
                                   bFollow ? Decision.FollowGap / 100.0f : -1.0f, Decision.AgentPos.X / 100.0,
                                   Decision.AgentPos.Y / 100.0, Decision.AgentSpeed / 100.0f);
                            if (Decision.Reason == YieldNone)
                            {
                                SafetySub->DebugLastYield.Remove(Entity);
                            }
                            else
                            {
                                SafetySub->DebugLastYield.Add(Entity, Decision.Reason);
                            }
                        }
                    }
                }

                // 1a. Pass a CARLA vehicle that has stood in this lane for PassStandingCarlaSeconds by
                // changing to an adjacent lane. A failed attempt is retried after 0.5 s.
                if (bPassCandidate && !LaneChanges[i].IsLaneChangeInProgress() &&
                    !LaneChanges[i].bBlockAllLaneChangesUntilNextLane && SafetySub->CanAttemptPass(Entity, Now))
                {
                    const FZoneGraphStorage *PassStorage =
                        ZoneGraphSub->GetZoneGraphStorage(Lanes[i].LaneHandle.DataHandle);
                    uint8 PassResult = PassGeometry;
                    int32 PassFromLane = INDEX_NONE;
                    int32 PassToLane = INDEX_NONE;
                    float PassProgression = 0.0f;
                    if (PassStorage != nullptr)
                    {
                        float PassHalfLen = MassRadius;
                        float PassHalfWid = 100.0f;
                        VehicleDimensions(SimParams, MassRadius, PassHalfLen, PassHalfWid);
                        PassResult = TryPassStandingVehicle(RoW, EntityManager, *TrafficSub, *PassStorage,
                                                            *TrafficSettings, MakeFragments(i, Entity), PassHalfLen,
                                                            PassHalfWid, static_cast<float>(MPos.Z), PassObstacleGap,
                                                            PassFromLane, PassToLane, PassProgression);
                    }
                    if (PassResult == PassOk)
                    {
                        SafetySub->BeginPassing(Entity, Now + kPassExemptSeconds);
                        ++SafetySub->PassesStarted;
                        if (DebugLevel >= 1)
                        {
                            UE_LOG(LogCarlaCitySample, Log,
                                   TEXT("CarlaMassRightOfWay: t=%.2f vehicle %d at (%.2f, %.2f) v %.2f passes CARLA "
                                        "actor %u (stood %.1f s, gap %.2f m): lane %d -> %d over %.1f m"),
                                   EpisodeTime, Entity.Index, MPos.X / 100.0, MPos.Y / 100.0, MassSpeed / 100.0f,
                                   PassCarlaId, SafetySub->GetCarlaStandingSeconds(PassCarlaId, Now),
                                   PassObstacleGap / 100.0f, PassFromLane, PassToLane, PassProgression / 100.0f);
                        }
                    }
                    else
                    {
                        ++SafetySub->PassBlockCounts[PassResult];
                        SafetySub->DeferPassAttempt(Entity, Now + kPassRetrySeconds);
                    }
                }

                // 1b. Stop at the CARLA stop line while the next intersection lane is closed.
                // Mass lanes end up to 4 m past it, so a Mass car waiting at red stood
                // where turning CARLA cars drive.
                if (bCheckStopLine && Lanes[i].LaneHandle.IsValid() && Ctrl.NextLane != nullptr &&
                    Ctrl.NextLane->ConstData.bIsIntersectionLane && !Ctrl.bCantStopAtLaneExit &&
                    (!Ctrl.NextLane->bIsOpen || Ctrl.NextLane->bIsAboutToClose))
                {
                    const float SetbackCm =
                        SafetySub->GetStopLineSetbackCm(Lanes[i].LaneHandle, Ctrl.NextLane, *ZoneGraphSub);
                    if (SetbackCm >= 0.0f)
                    {
                        float HalfLen = MassRadius;
                        float HalfWid = 100.0f;
                        VehicleDimensions(SimParams, MassRadius, HalfLen, HalfWid);
                        constexpr float StopLineMarginCm = 50.0f;
                        const float StopS = Lanes[i].LaneLength - SetbackCm - StopLineMarginCm - HalfLen -
                                            Lanes[i].DistanceAlongLane;
                        // On yellow, hold only cars that can still stop at about 3.5 m/s^2.
                        const float ComfortStopCm = MassSpeed * MassSpeed / (2.0f * 350.0f);
                        const bool bRed = !Ctrl.NextLane->bIsOpen;
                        if (StopS >= -50.0f && (bRed || StopS >= ComfortStopCm))
                        {
                            const float RandomFraction =
                                RandomFractions.Num() == Num ? float(RandomFractions[i].RandomFraction) : 0.5f;
                            const float MinObstacleGap =
                                FMath::Lerp(static_cast<float>(MinObstacleGapRange.X),
                                            static_cast<float>(MinObstacleGapRange.Y), RandomFraction);
                            const float BrakingTime =
                                FMath::Lerp(static_cast<float>(BrakingTimeRange.X),
                                            static_cast<float>(BrakingTimeRange.Y), RandomFraction);
                            const float Distance = FMath::Max(0.0f, StopS) + MinObstacleGap;
                            if (Distance < Avoid.DistanceToCollidingObstacle ||
                                Avoid.TimeToCollidingObstacle >= BrakingTime)
                            {
                                Avoid.DistanceToCollidingObstacle = Distance;
                                Avoid.TimeToCollidingObstacle = 0.0f;
                            }
                            ++SafetySub->StopLineStops;
                        }
                    }
                }

                // 2. Recycle Mass vehicles damaged or stalled inside an open intersection.
                const bool bDamaged =
                    bHasDamage && Damages[i].VehicleDamageState != EMassTrafficVehicleDamageState::None;
                const bool bOpenNext = (Ctrl.NextLane == nullptr) || Ctrl.NextLane->bIsOpen;
                const bool bIntersectionStall = Ctrl.CurrentLaneConstData.bIsIntersectionLane && bOpenNext &&
                                                MassSpeed < 15.0f;
                // 2b. Or standing well before the end of an ordinary lane, close behind the vehicle
                // it follows while that one is on another lane: a lane change or merge reference,
                // which MassTraffic keeps while both stand. A vehicle queued behind one on its own
                // lane is MassTraffic's ordinary following; one yielding here is held by step 1.
                bool bHeldMidLane = false;
                if (HeldMidLaneLimit > 0.0f && !Ctrl.CurrentLaneConstData.bIsIntersectionLane &&
                    MassSpeed < 15.0f && RowReason == YieldNone && Lanes.Num() == Num &&
                    NextVehicles.Num() == Num && Avoid.DistanceToNext < 1500.0f &&
                    Avoid.DistanceToCollidingObstacle >= 2000.0f &&
                    Lanes[i].LaneLength - Lanes[i].DistanceAlongLane >= 2000.0f + MassRadius)
                {
                    bHeldMidLane = true;
                    const FMassTrafficNextVehicleFragment &Next = NextVehicles[i];
                    if (Next.HasNextVehicle() && EntityManager.IsEntityActive(Next.GetNextVehicle()))
                    {
                        const FMassEntityView NextView(EntityManager, Next.GetNextVehicle());
                        const FMassZoneGraphLaneLocationFragment *NextLoc =
                            NextView.GetFragmentDataPtr<FMassZoneGraphLaneLocationFragment>();
                        // Neither on this lane nor on the lane it continues onto.
                        bHeldMidLane = NextLoc == nullptr || (NextLoc->LaneHandle != Lanes[i].LaneHandle &&
                                                              (Ctrl.NextLane == nullptr ||
                                                               NextLoc->LaneHandle != Ctrl.NextLane->LaneHandle));
                    }
                }
                const float StallSec = SafetySub->AccumulateStallTime(Entity, Dt,
                                                                      bDamaged || bIntersectionStall || bHeldMidLane);
                // Waiting for a gap in oncoming traffic may take a while; vehicles
                // waiting for each other in a cycle still clear after a minute.
                const float StallLimit = bWaitingForRightOfWay ? 60.0f : 22.0f;
                const bool bHeldTooLong = bHeldMidLane && StallSec >= HeldMidLaneLimit;
                if ((bDamaged && StallSec >= 15.0f) || (bIntersectionStall && StallSec >= StallLimit) ||
                    bHeldTooLong)
                {
                    bool bTooCloseToCarla = false;
                    for (const FActiveCarlaVehicle &CV : CarlaVehicles)
                    {
                        if (FVector::DistSquared2D(MPos, CV.Pos) < FMath::Square(1200.0))
                        {
                            bTooCloseToCarla = true;
                            break;
                        }
                    }
                    if (!bTooCloseToCarla || StallSec >= 35.0f)
                    {
                        if (bHeldTooLong && !bDamaged && !bIntersectionStall)
                        {
                            ++HeldMidLane::Recycled;
                            if (HeldMidLane::Logged < HeldMidLane::kMaxLogged)
                            {
                                ++HeldMidLane::Logged;
                                const FMassTrafficNextVehicleFragment &N = NextVehicles[i];
                                UE_LOG(LogCarlaCitySample, Log,
                                       TEXT("CarlaMassSafety: recycled e%d at (%.1f, %.1f) on lane %d, %.1f m before "
                                            "its end, after %.0f s standing %.1f m behind e%d on another lane "
                                            "(%d lane-change next, merging ghost e%d, splitting ghost e%d, own lane "
                                            "change %d)"),
                                       Entity.Index, MPos.X / 100.0, MPos.Y / 100.0, Lanes[i].LaneHandle.Index,
                                       (Lanes[i].LaneLength - Lanes[i].DistanceAlongLane) / 100.0f, StallSec,
                                       Avoid.DistanceToNext / 100.0f,
                                       N.HasNextVehicle() ? N.GetNextVehicle().Index : -1,
                                       N.NextVehicles_LaneChange.NumValid(),
                                       N.NextVehicle_MergingLaneGhost.IsSet() ? N.NextVehicle_MergingLaneGhost.Index
                                                                              : -1,
                                       N.NextVehicle_SplittingLaneGhost.IsSet()
                                           ? N.NextVehicle_SplittingLaneGhost.Index
                                           : -1,
                                       bHasLaneChange ? int32(LaneChanges[i].LaneChangeSide) : -1);
                            }
                        }
                        RecycleVehicle(i, Entity);
                        continue;
                    }
                }

                for (const FActiveCarlaVehicle &CV : CarlaVehicles)
                {
                    if (FMath::Abs(MPos.Z - CV.Pos.Z) > 450.0 ||
                        FVector::DistSquared2D(MPos, CV.Pos) > FMath::Square(5500.0))
                    {
                        continue;
                    }
                    const FVector RelFromCarla = MPos - CV.Pos;
                    const double AlongCarla = RelFromCarla.X * CV.Fwd2D.X + RelFromCarla.Y * CV.Fwd2D.Y;
                    const double LatCarla = RelFromCarla.X * CV.Right2D.X + RelFromCarla.Y * CV.Right2D.Y;

                    // 3. Spawn-zone protection: recycle Mass vehicles overlapping a newly
                    //    spawned CARLA vehicle or approaching behind it inside braking distance.
                    if (CV.bNewlySpawned)
                    {
                        const bool bOverlappingSpawn =
                            FMath::Abs(AlongCarla) < (CV.HalfLengthCm + MassRadius + 220.0) &&
                            FMath::Abs(LatCarla) < (CV.HalfWidthCm + 150.0);
                        const double BehindDist = -AlongCarla - (CV.HalfLengthCm + MassRadius);
                        const double BrakingNeed =
                            static_cast<double>(MassSpeed) * 1.1 +
                            (static_cast<double>(MassSpeed) * static_cast<double>(MassSpeed)) / 1300.0 +
                            450.0;
                        const bool bRearEndHazard =
                            ((MFwd | CV.Fwd2D) >= 0.70) &&
                            (FMath::Abs(LatCarla) <= CV.HalfWidthCm + 170.0) &&
                            (BehindDist >= -200.0 && BehindDist <= FMath::Min(4200.0, BrakingNeed)) &&
                            (MassSpeed > CV.SpeedCmS + 80.0f);
                        if (bOverlappingSpawn || bRearEndHazard)
                        {
                            RecycleVehicle(i, Entity);
                            break;
                        }
                    }

                    // 4. Take Mass lane changes cutting laterally into an active CARLA vehicle back to
                    //    their lane, and postpone new ones. A lane change that passes a standing CARLA
                    //    vehicle is exempt. MassTraffic puts the vehicle on the new lane when the lane
                    //    change starts and only blends the drawn body, so ending the progression would
                    //    move the body onto the new lane at once: TryReturnToInitialLane teleports it
                    //    back and blends from where it is drawn. If that is not possible the lane
                    //    change runs on.
                    if (bHasLaneChange &&
                        FMath::Abs(AlongCarla) < (CV.HalfLengthCm + MassRadius + 1500.0) &&
                        FMath::Abs(LatCarla) < 520.0 && !SafetySub->IsPassing(Entity, Now))
                    {
                        FMassTrafficVehicleLaneChangeFragment &LC = LaneChanges[i];
                        if (LC.IsLaneChangeInProgress() && bCanChangeLane && SafetySub->CanAttemptPass(Entity, Now))
                        {
                            uint8 ReturnResult = PassGeometry;
                            if (const FZoneGraphStorage *ReturnStorage =
                                    ZoneGraphSub->GetZoneGraphStorage(Lanes[i].LaneHandle.DataHandle))
                            {
                                float ReturnHalfLen = MassRadius;
                                float ReturnHalfWid = 100.0f;
                                VehicleDimensions(SimParams, MassRadius, ReturnHalfLen, ReturnHalfWid);
                                ReturnResult = TryReturnToInitialLane(RoW, EntityManager, *ReturnStorage,
                                                                      *TrafficSettings, MakeFragments(i, Entity),
                                                                      ReturnHalfLen, ReturnHalfWid,
                                                                      static_cast<float>(MPos.Z));
                            }
                            if (ReturnResult == PassOk)
                            {
                                SafetySub->BeginPassing(Entity, Now + kPassExemptSeconds);
                                ++SafetySub->PassReturns;
                                if (DebugLevel >= 1)
                                {
                                    UE_LOG(LogCarlaCitySample, Log,
                                           TEXT("CarlaMassRightOfWay: t=%.2f vehicle %d at (%.2f, %.2f) returns to "
                                                "its lane, at %.1f m along and %.1f m across the CARLA vehicle"),
                                           EpisodeTime, Entity.Index, MPos.X / 100.0, MPos.Y / 100.0,
                                           AlongCarla / 100.0, LatCarla / 100.0);
                                }
                            }
                            else
                            {
                                ++SafetySub->PassBlockCounts[ReturnResult];
                                SafetySub->DeferPassAttempt(Entity, Now + kPassRetrySeconds);
                            }
                        }
                        if (float(LC.LaneChangeCountdownSeconds) < 4.0f)
                        {
                            LC.LaneChangeCountdownSeconds = 4.0f;
                        }
                    }
                }
            }
        });

    SafetySub->ProcessorSeconds += FPlatformTime::Seconds() - StartSeconds;
    ++SafetySub->ProcessorFrames;
    if (DebugLevel != 0 && Now - SafetySub->LastDebugLogTime >= 10.0)
    {
        const int32 Frames = FMath::Max(1, SafetySub->ProcessorFrames);
        UE_LOG(LogCarlaCitySample, Log,
               TEXT("CarlaMassRightOfWay: %d vehicle checks (%.0f per frame, %d vehicles in the tables), "
                    "%d pedestrians, %d CARLA agents, radius %s; processor %.3f ms per frame over %d frames; "
                    "yields: CARLA in path %d, CARLA crossing %d, pedestrian %d, Mass priority %d; "
                    "CARLA stop line %d"),
               SafetySub->CheckedVehicles, static_cast<double>(SafetySub->CheckedVehicles) / Frames,
               Vehicles.Num(), Pedestrians.Num(), CarlaAgents.Num(),
               *(bUnlimitedRadius ? FString(TEXT("unlimited")) : FString::Printf(TEXT("%.0f m"), RadiusMetres)),
               1000.0 * SafetySub->ProcessorSeconds / Frames, SafetySub->ProcessorFrames,
               SafetySub->YieldCounts[YieldCarlaInPath], SafetySub->YieldCounts[YieldCarlaCrossing],
               SafetySub->YieldCounts[YieldPedestrian], SafetySub->YieldCounts[YieldMassPriority],
               SafetySub->StopLineStops);
        if (bPassEnabled)
        {
            UE_LOG(LogCarlaCitySample, Log,
                   TEXT("CarlaMassRightOfWay: lane changes around standing CARLA vehicles: %d started, "
                        "%d returned to their lane; not done: %s %d, %s %d, %s %d, %s %d, %s %d, %s %d, %s %d"),
                   SafetySub->PassesStarted, SafetySub->PassReturns,
                   PassResultName(PassNoLane), SafetySub->PassBlockCounts[PassNoLane],
                   PassResultName(PassLaneRule), SafetySub->PassBlockCounts[PassLaneRule],
                   PassResultName(PassGapShort), SafetySub->PassBlockCounts[PassGapShort],
                   PassResultName(PassTargetBusy), SafetySub->PassBlockCounts[PassTargetBusy],
                   PassResultName(PassCarlaOnTarget), SafetySub->PassBlockCounts[PassCarlaOnTarget],
                   PassResultName(PassGeometry), SafetySub->PassBlockCounts[PassGeometry],
                   PassResultName(PassTeleport), SafetySub->PassBlockCounts[PassTeleport]);
        }
        SafetySub->LastDebugLogTime = Now;
        SafetySub->CheckedVehicles = 0;
        SafetySub->StopLineStops = 0;
        SafetySub->ProcessorSeconds = 0.0;
        SafetySub->ProcessorFrames = 0;
        SafetySub->PassesStarted = 0;
        SafetySub->PassReturns = 0;
        FMemory::Memzero(SafetySub->PassBlockCounts, sizeof(SafetySub->PassBlockCounts));
        FMemory::Memzero(SafetySub->YieldCounts, sizeof(SafetySub->YieldCounts));
    }
}
