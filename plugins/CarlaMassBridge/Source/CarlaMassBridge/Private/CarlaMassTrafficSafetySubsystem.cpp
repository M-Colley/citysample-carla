// Copyright (c) 2026 City Sample -> CARLA.
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#include "CarlaMassTrafficSafetySubsystem.h"

#include "CarlaCitySampleLog.h"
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

#include "Mass/EntityFragments.h"
#include "MassActorSubsystem.h"
#include "MassCommonFragments.h"
#include "MassCrowdFragments.h"
#include "MassEntityManager.h"
#include "MassExecutionContext.h"
#include "MassMovementFragments.h"
#include "MassRepresentationActorManagement.h"
#include "MassRepresentationFragments.h"
#include "MassRepresentationSubsystem.h"
#include "MassSimulationLOD.h"
#include "MassTraffic.h"
#include "MassTrafficFragments.h"
#include "MassTrafficSettings.h"
#include "MassTrafficSubsystem.h"
#include "MassTrafficVehicleSimulationTrait.h"
#include "MassZoneGraphNavigationFragments.h"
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

  static TAutoConsoleVariable<float> CVarCarlaMassRightOfWayRadius(
      TEXT("carla.MassBridge.RightOfWayRadius"),
      250.0f,
      TEXT("Metres around any CARLA vehicle, CARLA walker or the spectator inside which "
           "MassTraffic vehicles run the right-of-way checks (default 250)."),
      ECVF_Default);

  static TAutoConsoleVariable<int32> CVarCarlaMassRightOfWayDebug(
      TEXT("carla.MassBridge.RightOfWayDebug"),
      0,
      TEXT("Log right-of-way yield counts every 10 s.\n"
           "  0: off (default)\n"
           "  1: counts\n"
           "  2: counts, and one line per vehicle whenever its yield reason changes"),
      ECVF_Default);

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
    auto Consider = [&Out](float StopS, uint8 Reason, bool bWaiting, const FVector2D &AgentPos, float AgentSpeed)
    {
      if (StopS < Out.StopS)
      {
        Out.StopS = StopS;
        Out.Reason = Reason;
        Out.bWaiting = bWaiting;
        Out.AgentPos = AgentPos;
        Out.AgentSpeed = AgentSpeed;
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
        Consider(Gap - (bPed ? kStandingPedestrianGap : kStandingVehicleGap), InPath, false, A.Pos, A.Speed);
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
}

bool UCarlaMassTrafficSafetySubsystem::DoesSupportWorldType(const EWorldType::Type WorldType) const
{
    return WorldType == EWorldType::Game || WorldType == EWorldType::PIE;
}

void UCarlaMassTrafficSafetySubsystem::Deinitialize()
{
    CarlaVehicleFirstSeenTime.Reset();
    StalledSecondsByEntity.Reset();
    ConflictCache.Reset();
    Super::Deinitialize();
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
    TrafficVehicleQuery.AddRequirement<FMassZoneGraphLaneLocationFragment>(
        EMassFragmentAccess::ReadOnly, EMassFragmentPresence::Optional);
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

    UMassRepresentationSubsystem *RepSub = World->GetSubsystem<UMassRepresentationSubsystem>();
    const double Now = World->GetTimeSeconds();
    const float Dt = Context.GetDeltaTimeSeconds();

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

    // Right-of-way inputs: pedestrians and every Mass vehicle near a CARLA agent
    // or the spectator.
    const UMassTrafficSettings *TrafficSettings = GetDefault<UMassTrafficSettings>();
    const UZoneGraphSubsystem *ZoneGraphSub = World->GetSubsystem<UZoneGraphSubsystem>();
    const UMassTrafficSubsystem *TrafficSub = World->GetSubsystem<UMassTrafficSubsystem>();
    const bool bRightOfWay = CVarCarlaMassRightOfWay.GetValueOnGameThread() != 0 &&
                             !InterestCentres.IsEmpty() && ZoneGraphSub != nullptr &&
                             TrafficSub != nullptr && TrafficSettings != nullptr;
    const double InterestRadius =
        FMath::Max(0.0f, CVarCarlaMassRightOfWayRadius.GetValueOnGameThread()) * 100.0;
    auto NearInterest = [&InterestCentres, InterestRadius](const FVector2D &P, double Extra)
    {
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

    TArray<FAgent> Pedestrians;
    TMap<FIntPoint, TArray<int32>> PedestrianGrid;
    TArray<FMassVehicleState> Vehicles;
    TMap<uint64, TArray<int32>> VehiclesOnLane;
    TMap<uint64, TArray<int32>> VehiclesBoundForLane;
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
    const FVector2D MinObstacleGapRange = TrafficSettings != nullptr
                                              ? TrafficSettings->MinimumDistanceToObstacleRange
                                              : FVector2D(80.0, 300.0);
    const FVector2D BrakingTimeRange = TrafficSettings != nullptr
                                           ? TrafficSettings->ObstacleAvoidanceBrakingTimeRange
                                           : FVector2D(1.5, 3.0);
    const int32 DebugLevel = CVarCarlaMassRightOfWayDebug.GetValueOnGameThread();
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
            const TConstArrayView<FMassZoneGraphLaneLocationFragment> Lanes =
                ChunkCtx.GetFragmentView<FMassZoneGraphLaneLocationFragment>();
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
            const bool bCheckRightOfWay = bRightOfWay && Lanes.Num() == Num &&
                FMassSimulationVariableTickChunkFragment::ShouldTickChunkThisFrame(ChunkCtx);

            auto RecycleVehicle = [&](int32 Idx, FMassEntityHandle Entity)
            {
                Controls[Idx].Speed = 0.0f;
                if (bHasActor && RepSub != nullptr && Actors[Idx].IsValid())
                {
                    UMassRepresentationActorManagement::ReleaseAnyActorOrCancelAnySpawning(
                        *RepSub, Entity, Actors[Idx], Reps[Idx]);
                }
                if (bHasActor)
                {
                    Reps[Idx].CurrentRepresentation = EMassRepresentationType::None;
                }
                if (bHasRepLOD)
                {
                    RepLODs[Idx].LOD = EMassLOD::Off;
                }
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

                // 2. Recycle Mass vehicles damaged or stalled inside an open intersection.
                const bool bDamaged =
                    bHasDamage && Damages[i].VehicleDamageState != EMassTrafficVehicleDamageState::None;
                const bool bOpenNext = (Ctrl.NextLane == nullptr) || Ctrl.NextLane->bIsOpen;
                const bool bIntersectionStall = Ctrl.CurrentLaneConstData.bIsIntersectionLane && bOpenNext &&
                                                MassSpeed < 15.0f;
                const float StallSec =
                    SafetySub->AccumulateStallTime(Entity, Dt, bDamaged || bIntersectionStall);
                // Waiting for a gap in oncoming traffic may take a while; vehicles
                // waiting for each other in a cycle still clear after a minute.
                const float StallLimit = bWaitingForRightOfWay ? 60.0f : 22.0f;
                if ((bDamaged && StallSec >= 15.0f) || (bIntersectionStall && StallSec >= StallLimit))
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

                    // 4. Cancel Mass lane changes cutting laterally into an active CARLA vehicle.
                    if (bHasLaneChange &&
                        FMath::Abs(AlongCarla) < (CV.HalfLengthCm + MassRadius + 1500.0) &&
                        FMath::Abs(LatCarla) < 520.0)
                    {
                        FMassTrafficVehicleLaneChangeFragment &LC = LaneChanges[i];
                        if (LC.IsLaneChangeInProgress())
                        {
                            LC.EndLaneChangeProgression(Lights[i], NextVehicles[i], EntityManager);
                        }
                        if (float(LC.LaneChangeCountdownSeconds) < 4.0f)
                        {
                            LC.LaneChangeCountdownSeconds = 4.0f;
                        }
                    }
                }
            }
        });

    if (DebugLevel != 0 && Now - SafetySub->LastDebugLogTime >= 10.0)
    {
        UE_LOG(LogCarlaCitySample, Log,
               TEXT("CarlaMassRightOfWay: %d vehicle checks, %d pedestrians, %d CARLA agents; yields: "
                    "CARLA in path %d, CARLA crossing %d, pedestrian %d, Mass priority %d"),
               SafetySub->CheckedVehicles, Pedestrians.Num(), CarlaAgents.Num(),
               SafetySub->YieldCounts[YieldCarlaInPath], SafetySub->YieldCounts[YieldCarlaCrossing],
               SafetySub->YieldCounts[YieldPedestrian], SafetySub->YieldCounts[YieldMassPriority]);
        SafetySub->LastDebugLogTime = Now;
        SafetySub->CheckedVehicles = 0;
        FMemory::Memzero(SafetySub->YieldCounts, sizeof(SafetySub->YieldCounts));
    }
}
