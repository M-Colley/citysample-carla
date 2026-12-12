// Copyright (c) 2026 City Sample -> CARLA.
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#include "CarlaTrafficLightSyncProcessor.h"

#include "CarlaCitySampleLog.h"
#include "CarlaMassBridgeSubsystem.h"
#include "CarlaMassTrafficSafetySubsystem.h"

#include "Carla/Actor/ActorRegistry.h"
#include "Carla/Actor/CarlaActor.h"
#include "Carla/Game/CarlaEpisode.h"
#include "Carla/Game/CarlaStatics.h"
#include "Carla/Traffic/TrafficLightBase.h"
#include "Carla/Traffic/TrafficLightComponent.h"
#include "Carla/Traffic/TrafficLightController.h"
#include "Carla/Traffic/TrafficLightGroup.h"
#include "Carla/Traffic/TrafficLightState.h"
#include "Carla/Vehicle/CarlaWheeledVehicle.h"

#include "Components/BoxComponent.h"
#include "Components/PrimitiveComponent.h"
#include "Engine/World.h"
#include "EngineUtils.h"
#include "HAL/IConsoleManager.h"

#include "MassCommonFragments.h"
#include "MassEntityManager.h"
#include "MassEntitySubsystem.h"
#include "MassEntityView.h"
#include "MassExecutionContext.h"
#include "MassCrowdSubsystem.h"
#include "MassTraffic.h"
#include "MassTrafficFragments.h"
#include "MassTrafficMovement.h"
#include "MassTrafficSettings.h"
#include "MassTrafficSubsystem.h"
#include "MassTrafficUpdateIntersectionsProcessor.h"
#include "MassZoneGraphNavigationFragments.h"
#include "ZoneGraphQuery.h"
#include "ZoneGraphSubsystem.h"
#include "ZoneGraphTypes.h"

namespace
{
  // UCarlaStopSignSubsystem's hidden helper is an ATrafficLightBase without a
  // light at z = -500 m. Counting it reported one unmatched CARLA light, and a
  // helper spawned after binding would have forced a full re-binding.
  bool IsStopSignHelper(const AActor *Actor)
  {
    return Actor->ActorHasTag(FName(TEXT("CarlaStopSignSentinel")));
  }

  static TAutoConsoleVariable<int32> CVarCarlaSyncTrafficLights(
      TEXT("carla.MassBridge.SyncTrafficLights"),
      1,
      TEXT("Synchronise Epic's MassTraffic intersection lights and CARLA's traffic.traffic_light actors.\n"
           "  0: off (independent timers)\n"
           "  1: Mass -> CARLA with CARLA-vehicle demand actuation (default; auto-falls back to CARLA -> Mass when MassTraffic vehicles are disabled)\n"
           "  2: CARLA -> Mass (CARLA controllers and Python set_state() drive City Sample overhead lights and lanes)"),
      ECVF_Default);

  static TAutoConsoleVariable<int32> CVarCarlaActuateSignalisedIntersections(
      TEXT("carla.MassBridge.ActuateSignalisedIntersections"),
      1,
      TEXT("Keep signalised MassTraffic intersections actuated before EndPhysics so "
           "every phase executes its full Green -> Yellow -> Red cycle even in light "
           "or empty ambient Mass traffic.\n"
           "  0: off\n"
           "  1: on (default)"),
      ECVF_Default);

  static TAutoConsoleVariable<int32> CVarCarlaHideDuplicateTrafficLights(
      TEXT("carla.MassBridge.HideDuplicateCarlaTrafficLights"),
      0,
      TEXT("Hide CARLA's OpenDRIVE-spawned traffic light pole meshes when bound to an authored "
           "City Sample overhead MassTraffic light (preserving stop-line trigger boxes).\n"
           "  0: keep CARLA poles visible and state-synced (default)\n"
           "  1: hide bound CARLA pole meshes"),
      ECVF_Default);

  static TAutoConsoleVariable<float> CVarCarlaCrosswalkWalkSpeed(
      TEXT("carla.MassBridge.CrosswalkWalkSpeed"),
      1.2f,
      TEXT("Mode 2: walking speed (m/s) used for pedestrian clearance. A crosswalk lets "
           "pedestrians start only while every crossing approach stays red for at least "
           "length / speed + CrosswalkClearanceMargin seconds, read from the CARLA "
           "controller plan.\n"
           "  <= 0: legacy rule (open whenever the crossing approaches are red)\n"
           "  1.2 : default"),
      ECVF_Default);

  static TAutoConsoleVariable<float> CVarCarlaCrosswalkClearanceMargin(
      TEXT("carla.MassBridge.CrosswalkClearanceMargin"),
      1.0f,
      TEXT("Mode 2: seconds added to each crosswalk's walking time (default 1.0)."),
      ECVF_Default);

  static TAutoConsoleVariable<int32> CVarCarlaCrosswalkMinGreen(
      TEXT("carla.MassBridge.CrosswalkMinGreen"),
      1,
      TEXT("Mode 2: lengthen CARLA light phases so that every bound crosswalk gets, once per "
           "cycle, a red window on its crossing approaches of at least length / "
           "CrosswalkWalkSpeed + CrosswalkClearanceMargin (pedestrian minimum green). The "
           "longest green of a non-conflicting light in that window is lengthened, or the "
           "all-red time when no such light exists.\n"
           "  1: lengthen phases (default)\n"
           "  0: keep CARLA's light times and restore any this setting changed"),
      ECVF_Default);

  static TAutoConsoleVariable<float> CVarCarlaIntersectionClearanceTimeout(
      TEXT("carla.MassBridge.IntersectionClearanceTimeout"),
      8.0f,
      TEXT("Seconds a MassTraffic signalised intersection may wait, after its period expired, for the "
           "lanes that close next and the current crosswalks to empty. MassTraffic waits without "
           "limit, so one vehicle stuck in a junction stopped its signal cycle and, through the "
           "queues, those of its neighbours (SyncTrafficLights 1). After this time the next period "
           "starts anyway, also with pedestrians still on a crosswalk (default 8). 0 restores the "
           "unlimited wait."),
      ECVF_Default);

  /// Seconds until a CARLA light next shows green, from its group's controller
  /// plan: 0 while green, max() while its group is frozen on another state,
  /// and < 0 when the active controller cannot be identified this frame.
  /// Assumes each controller cycles Green -> Yellow -> Red, as CARLA builds them.
  double SecondsUntilGreen(UTrafficLightComponent *Comp)
  {
    if (Comp->GetLightState() == ETrafficLightState::Green)
    {
      return 0.0;
    }
    UTrafficLightController *Own = Comp->GetController();
    ATrafficLightGroup *Group = Comp->GetGroup();
    if (Own == nullptr || Group == nullptr)
    {
      return -1.0;
    }
    if (Group->IsFrozen())
    {
      return TNumericLimits<double>::Max();
    }
    const TArray<TObjectPtr<UTrafficLightController>> &Ctrls = Group->GetControllers();
    const int32 Num = Ctrls.Num();
    auto Cycle = [](const UTrafficLightController *C)
    { return double(C->GetGreenTime()) + C->GetYellowTime() + C->GetRedTime(); };
    auto Remaining = [](const UTrafficLightController *C)
    {
      // Idle controllers rest on Red with ElapsedTime 0; the active one is
      // somewhere in its own Green -> Yellow -> Red.
      const ETrafficLightState S = C->GetCurrentState().State;
      double Left = FMath::Max(0.0, double(C->GetCurrentState().Time) - C->GetElapsedTime());
      if (S == ETrafficLightState::Green)
      {
        Left += C->GetYellowTime() + C->GetRedTime();
      }
      else if (S == ETrafficLightState::Yellow)
      {
        Left += C->GetRedTime();
      }
      return Left;
    };
    int32 Active = INDEX_NONE;
    int32 OwnIdx = INDEX_NONE;
    for (int32 I = 0; I < Num; ++I)
    {
      const UTrafficLightController *C = Ctrls[I];
      if (C == nullptr)
      {
        return -1.0;
      }
      if (C == Own)
      {
        OwnIdx = I;
      }
      if (Active == INDEX_NONE &&
          (C->GetCurrentState().State != ETrafficLightState::Red || C->GetElapsedTime() > 0.0f))
      {
        Active = I;
      }
    }
    if (Active == INDEX_NONE || OwnIdx == INDEX_NONE)
    {
      return -1.0;
    }
    double T = Remaining(Ctrls[Active]);
    for (int32 Step = 1; Step < Num; ++Step)
    {
      const int32 I = (Active + Step) % Num;
      if (I == OwnIdx)
      {
        return T;
      }
      T += Cycle(Ctrls[I]);
    }
    return T; // own controller is active and past green: wait a full round
  }

  struct FApproachBoxSample
  {
    FVector Pos = FVector::ZeroVector;
    FVector Dir2D = FVector::ForwardVector;
  };

  bool ExtractApproachSamples(const UTrafficLightComponent *Comp,
                              const ATrafficLightBase *Light,
                              TArray<FApproachBoxSample> &OutSamples,
                              FVector &OutMeanPos,
                              FVector &OutMeanDir2D)
  {
    OutSamples.Reset();
    OutMeanPos = FVector::ZeroVector;
    OutMeanDir2D = FVector::ZeroVector;

    if (Comp != nullptr)
    {
      const TArray<UBoxComponent *> Boxes = Comp->GetEffectTriggerVolume();
      for (const UBoxComponent *Box : Boxes)
      {
        if (!IsValid(Box))
        {
          continue;
        }
        const FVector Loc = Box->GetComponentLocation();
        FVector Dir = Box->GetForwardVector();
        Dir.Z = 0.0;
        if (!Dir.Normalize())
        {
          continue;
        }
        OutSamples.Add(FApproachBoxSample{Loc, Dir});
        OutMeanPos += Loc;
        OutMeanDir2D += Dir;
      }
    }

    if (OutSamples.Num() > 0)
    {
      OutMeanPos /= static_cast<double>(OutSamples.Num());
      if (!OutMeanDir2D.Normalize())
      {
        OutMeanDir2D = OutSamples[0].Dir2D;
      }
      return true;
    }

    if (IsValid(Light))
    {
      OutMeanPos = Light->GetActorLocation();
      // ATrafficLightManager::SpawnTrafficLights adds +90 deg yaw to OpenDRIVE signal orientation.
      FVector Dir = (Light->GetActorRotation() - FRotator(0.0f, 90.0f, 0.0f)).Vector();
      Dir.Z = 0.0;
      if (Dir.Normalize())
      {
        OutMeanDir2D = Dir;
        OutSamples.Add(FApproachBoxSample{OutMeanPos, OutMeanDir2D});
        return true;
      }
    }
    return false;
  }

  bool GetZoneLaneStartEndAndDirs(const FZoneGraphStorage &Storage,
                                  int32 LaneIndex,
                                  FVector &OutStart,
                                  FVector &OutStartDir2D,
                                  FVector &OutEnd,
                                  FVector &OutEndDir2D)
  {
    if (!Storage.Lanes.IsValidIndex(LaneIndex))
    {
      return false;
    }
    const FZoneLaneData &Lane = Storage.Lanes[LaneIndex];
    if (Lane.PointsEnd - Lane.PointsBegin < 2 ||
        !Storage.LanePoints.IsValidIndex(Lane.PointsBegin) ||
        !Storage.LanePoints.IsValidIndex(Lane.PointsEnd - 1))
    {
      return false;
    }
    OutStart = Storage.LanePoints[Lane.PointsBegin];
    OutEnd = Storage.LanePoints[Lane.PointsEnd - 1];

    FVector RawStartDir = OutEnd - OutStart;
    const FVector FirstSeg = Storage.LanePoints[Lane.PointsBegin + 1] - OutStart;
    if (FirstSeg.SizeSquared2D() > 1.0)
    {
      RawStartDir = FirstSeg;
    }
    RawStartDir.Z = 0.0;
    if (!RawStartDir.Normalize())
    {
      return false;
    }
    OutStartDir2D = RawStartDir;

    FVector RawEndDir = OutEnd - OutStart;
    const FVector LastSeg = OutEnd - Storage.LanePoints[Lane.PointsEnd - 2];
    if (LastSeg.SizeSquared2D() > 1.0)
    {
      RawEndDir = LastSeg;
    }
    RawEndDir.Z = 0.0;
    if (!RawEndDir.Normalize())
    {
      OutEndDir2D = OutStartDir2D;
    }
    else
    {
      OutEndDir2D = RawEndDir;
    }
    return true;
  }

  double PointToSegmentDistSq2D(const FVector &P, const FVector &A, const FVector &B)
  {
    const double Dx = B.X - A.X;
    const double Dy = B.Y - A.Y;
    const double LenSq = Dx * Dx + Dy * Dy;
    double T = 0.0;
    if (LenSq > 1e-6)
    {
      T = FMath::Clamp(((P.X - A.X) * Dx + (P.Y - A.Y) * Dy) / LenSq, 0.0, 1.0);
    }
    const double Px = A.X + T * Dx - P.X;
    const double Py = A.Y + T * Dy - P.Y;
    return Px * Px + Py * Py;
  }

  ETrafficLightState MassFlagsToCarlaState(EMassTrafficLightStateFlags Flags,
                                           const TArray<FZoneGraphTrafficLaneData *> &ControlledLanes)
  {
    if ((Flags & EMassTrafficLightStateFlags::VehiclePrepareToStop) !=
        EMassTrafficLightStateFlags::None)
    {
      return ETrafficLightState::Yellow;
    }
    if ((Flags & EMassTrafficLightStateFlags::VehicleGo) !=
        EMassTrafficLightStateFlags::None)
    {
      // Guard against the 1-frame AdvancePeriod transition on un-actuated distant
      // intersections where UpdateTrafficLightsForCurrentPeriod sets VehicleGo
      // while SoftClose kept every controlled vehicle lane closed.
      if (ControlledLanes.Num() > 0)
      {
        bool bAnyOpen = false;
        bool bAnyAboutToClose = false;
        for (const FZoneGraphTrafficLaneData *Lane : ControlledLanes)
        {
          if (Lane != nullptr && Lane->bIsOpen)
          {
            bAnyOpen = true;
            bAnyAboutToClose |= Lane->bIsAboutToClose;
          }
        }
        if (!bAnyOpen)
        {
          return ETrafficLightState::Red;
        }
        if (bAnyAboutToClose)
        {
          return ETrafficLightState::Yellow;
        }
      }
      return ETrafficLightState::Green;
    }
    return ETrafficLightState::Red;
  }

  ETrafficLightState MassLanesToCarlaState(
      const TArray<FZoneGraphTrafficLaneData *> &ControlledLanes)
  {
    bool bAnyOpen = false;
    bool bAllOpenAboutToClose = true;
    for (const FZoneGraphTrafficLaneData *Lane : ControlledLanes)
    {
      if (Lane != nullptr && Lane->bIsOpen)
      {
        bAnyOpen = true;
        if (!Lane->bIsAboutToClose)
        {
          bAllOpenAboutToClose = false;
        }
      }
    }
    if (!bAnyOpen)
    {
      return ETrafficLightState::Red;
    }
    return bAllOpenAboutToClose ? ETrafficLightState::Yellow : ETrafficLightState::Green;
  }

  void RepairRetimedIntersectionPeriods(FMassTrafficIntersectionFragment &Frag)
  {
    const int32 NumPeriods = Frag.Periods.Num();
    const int32 NumLights = Frag.TrafficLights.Num();
    if (!Frag.bHasTrafficLights || NumPeriods <= 0)
    {
      return;
    }

    // UMassTrafficRetimeIntersectionPeriodsFieldOperation removes 0-duration periods
    // AFTER FMassTrafficIntersectionFragment::Finalize() already baked
    // VehicleLaneIndices_ClosedInNextPeriod and bWillAllVehicleLanesCloseInNextPeriodForThisTrafficLight,
    // leaving 4-way intersections with false flags that jump Green -> Red with 0 s of Yellow.
    // Re-finalize every surviving period against its actual successor period.
    for (int32 P = 0; P < NumPeriods; ++P)
    {
      FMassTrafficPeriod &ThisPeriod = Frag.Periods[P];
      FMassTrafficPeriod &NextPeriod = Frag.Periods[(P + 1) % NumPeriods];

      if (ThisPeriod.VehicleLanes.IsEmpty())
      {
        for (int32 L = 0; L < NumLights; ++L)
        {
          if (FMassTrafficLightControl *Ctrl = ThisPeriod.GetTrafficLightControl(static_cast<int8>(L)))
          {
            Ctrl->TrafficLightStateFlags =
                Ctrl->TrafficLightStateFlags & EMassTrafficLightStateFlags::PedestrianGo;
          }
        }
        continue;
      }

      if (float(ThisPeriod.Duration) < 6.0f)
      {
        ThisPeriod.Duration = 6.0f;
      }

      ThisPeriod.VehicleLaneIndices_ClosedInNextPeriod.Reset();
      for (int32 I = 0; I < ThisPeriod.VehicleLanes.Num() && I <= 255; ++I)
      {
        FZoneGraphTrafficLaneData *Lane = ThisPeriod.VehicleLanes[I];
        if (Lane != nullptr && !NextPeriod.VehicleLanes.Contains(Lane))
        {
          ThisPeriod.VehicleLaneIndices_ClosedInNextPeriod.Add(static_cast<uint8>(I));
        }
      }

      for (int32 L = 0; L < NumLights; ++L)
      {
        const int8 LightIdx = static_cast<int8>(L);
        FMassTrafficLightControl *ThisCtrl = ThisPeriod.GetTrafficLightControl(LightIdx);
        if (ThisCtrl == nullptr ||
            (ThisCtrl->TrafficLightStateFlags & EMassTrafficLightStateFlags::VehicleGo) ==
                EMassTrafficLightStateFlags::None)
        {
          continue;
        }

        FMassTrafficLightControl *NextCtrl = NextPeriod.GetTrafficLightControl(LightIdx);
        if (NextCtrl == nullptr)
        {
          NextPeriod.AddTrafficLightControl(LightIdx, EMassTrafficLightStateFlags::None);
          NextCtrl = NextPeriod.GetTrafficLightControl(LightIdx);
        }

        const bool bStaysGreenInNext =
            !NextPeriod.VehicleLanes.IsEmpty() &&
            (NextCtrl != nullptr) &&
            ((NextCtrl->TrafficLightStateFlags & EMassTrafficLightStateFlags::VehicleGo) !=
             EMassTrafficLightStateFlags::None);
        ThisCtrl->bWillAllVehicleLanesCloseInNextPeriodForThisTrafficLight = !bStaysGreenInNext;
      }
    }

    // Ensure the initially active vehicle period starts open so Frame 0 never
    // zoom-skips an un-actuated startup period without a Yellow interval.
    FMassTrafficPeriod &Active = Frag.GetCurrentPeriod();
    if (!Active.VehicleLanes.IsEmpty())
    {
      if (float(Frag.PeriodTimeRemaining) < 3.5f)
      {
        Frag.PeriodTimeRemaining = Active.Duration;
      }
      for (FZoneGraphTrafficLaneData *Lane : Active.VehicleLanes)
      {
        if (Lane != nullptr && Lane->ConstData.bIsIntersectionLane)
        {
          Lane->bIsOpen = true;
          Lane->bIsAboutToClose = false;
        }
      }
      Frag.LastVehicleLanesActionAppliedToCurrentPeriod = EMassTrafficPeriodLanesAction::Open;
      Frag.UpdateTrafficLightsForCurrentPeriod();
    }
  }

  /// The intersection that opens and closes an intersection lane.
  struct FStallLaneOwner
  {
    int32 ZoneIndex = INDEX_NONE;
    bool bHasTrafficLights = false;
    int32 NumPeriods = 0;
    int32 CurrentPeriod = 0;
    float PeriodTimeRemaining = 0.0f;
    uint32 PeriodMask = 0;
  };

  enum EStallKind : uint8
  {
    StallMoving,
    StallFollowing,
    StallLaneEndClosed,
    StallLaneEndNoRoom,
    StallLaneEndNoNextLane,
    StallLaneEndGo,
    StallObstacle,
    StallOther,
    StallKindNum
  };

  const TCHAR *const StallKindNames[StallKindNum] = {
      TEXT("moving"), TEXT("queued behind a vehicle on the same lane"),
      TEXT("at lane end, next lane closed or closing"), TEXT("at lane end, no room after the intersection"),
      TEXT("at lane end, no next lane"), TEXT("at lane end, MassTraffic says go"),
      TEXT("braking for an obstacle"), TEXT("stopped elsewhere")};

  const TCHAR *LaneStateText(const FZoneGraphTrafficLaneData *Lane)
  {
    if (Lane == nullptr)
    {
      return TEXT("none");
    }
    return !Lane->bIsOpen ? TEXT("closed") : (Lane->bIsAboutToClose ? TEXT("closing") : TEXT("open"));
  }

  /// carla.MassBridge.DumpTrafficStall [samples]: logs why stopped MassTraffic vehicles stand
  /// still, using MassTraffic's own lane-exit rule (UE::MassTraffic::ShouldStopAtLaneExit), and
  /// which lane and intersection counters disagree with the vehicles on the lanes. Reads only.
  void DumpTrafficStall(const TArray<FString> &Args, UWorld *World)
  {
    const int32 MaxSamples = Args.Num() > 0 ? FMath::Max(0, FCString::Atoi(*Args[0])) : 6;
    UMassEntitySubsystem *EntitySub = World != nullptr ? World->GetSubsystem<UMassEntitySubsystem>() : nullptr;
    UMassTrafficSubsystem *TrafficSub = World != nullptr ? World->GetSubsystem<UMassTrafficSubsystem>() : nullptr;
    const UMassCrowdSubsystem *Crowd = World != nullptr ? World->GetSubsystem<UMassCrowdSubsystem>() : nullptr;
    if (EntitySub == nullptr || TrafficSub == nullptr)
    {
      UE_LOG(LogCarlaCitySample, Warning, TEXT("TrafficStall: this world has no Mass or MassTraffic subsystem"));
      return;
    }
    FMassEntityManager &EM = EntitySub->GetMutableEntityManager();
    if (EM.IsProcessing())
    {
      UE_LOG(LogCarlaCitySample, Warning, TEXT("TrafficStall: Mass is processing; run the command again"));
      return;
    }
    const UMassTrafficSettings *Settings = GetDefault<UMassTrafficSettings>();
    const double Now = World->GetTimeSeconds();

    // Intersections: which one opens each intersection lane, and which ones wait to advance.
    TMap<const FZoneGraphTrafficLaneData *, FStallLaneOwner> Owners;
    int32 NumSignal = 0, NumStop = 0, SignalWaiting = 0, StopWaiting = 0, SignalHeld = 0;
    int32 WaitOnVehicles = 0, WaitOnRecycled = 0, WaitOnReservations = 0, WaitOnPedestrians = 0, WaitClear = 0;
    TArray<FString> WaitSamples;
    {
      FMassEntityQuery Query(EM.AsShared());
      Query.AddRequirement<FMassTrafficIntersectionFragment>(EMassFragmentAccess::ReadOnly);
      FMassExecutionContext Ctx(EM, 0.0f);
      Query.ForEachEntityChunk(Ctx, [&](FMassExecutionContext &C)
      {
        const TConstArrayView<FMassTrafficIntersectionFragment> Frags =
            C.GetFragmentView<FMassTrafficIntersectionFragment>();
        for (const FMassTrafficIntersectionFragment &F : Frags)
        {
          if (F.Periods.IsEmpty() || !F.Periods.IsValidIndex(F.CurrentPeriodIndex))
          {
            continue;
          }
          const float PTR = float(F.PeriodTimeRemaining);
          ++(F.bHasTrafficLights ? NumSignal : NumStop);
          SignalHeld += (F.bHasTrafficLights && PTR > 600.0f) ? 1 : 0;
          for (int32 P = 0; P < F.Periods.Num(); ++P)
          {
            for (const FZoneGraphTrafficLaneData *Lane : F.Periods[P].VehicleLanes)
            {
              if (Lane != nullptr)
              {
                FStallLaneOwner &O = Owners.FindOrAdd(Lane);
                O.ZoneIndex = F.ZoneIndex;
                O.bHasTrafficLights = F.bHasTrafficLights;
                O.NumPeriods = F.Periods.Num();
                O.CurrentPeriod = F.CurrentPeriodIndex;
                O.PeriodTimeRemaining = PTR;
                O.PeriodMask |= (P < 32) ? (1u << P) : 0u;
              }
            }
          }
          if (PTR > 0.0f)
          {
            continue;
          }
          ++(F.bHasTrafficLights ? SignalWaiting : StopWaiting);
          const FMassTrafficPeriod &Cur = F.Periods[F.CurrentPeriodIndex];
          int32 OnLanes = 0, Recycled = 0, Reserved = 0, Peds = 0;
          const int32 NumClosing =
              Cur.NumVehicleLanes(EMassTrafficIntersectionVehicleLaneType::VehicleLane_ClosedInNextPeriod);
          for (int32 I = 0; I < NumClosing; ++I)
          {
            if (const FZoneGraphTrafficLaneData *Lane = Cur.GetVehicleLane(
                    I, EMassTrafficIntersectionVehicleLaneType::VehicleLane_ClosedInNextPeriod))
            {
              OnLanes += Lane->NumVehiclesOnLane;
              Reserved += Lane->NumReservedVehiclesOnLane;
              Lane->ForEachVehicleOnLane(EM, [&Recycled](const FMassEntityView &V, FMassTrafficNextVehicleFragment &,
                                                         FMassZoneGraphLaneLocationFragment &)
              {
                Recycled += V.HasTag<FMassTrafficRecyclableVehicleTag>() ? 1 : 0;
                return true;
              });
            }
          }
          if (Crowd != nullptr)
          {
            for (const int32 CW : Cur.CrosswalkLanes)
            {
              if (const FCrowdTrackingLaneData *T =
                      Crowd->GetCrowdTrackingLaneData(FZoneGraphLaneHandle(CW, F.ZoneGraphDataHandle)))
              {
                Peds += T->NumEntitiesOnLane;
              }
            }
          }
          WaitOnVehicles += (OnLanes > 0) ? 1 : 0;
          WaitOnRecycled += (Recycled > 0) ? 1 : 0;
          WaitOnReservations += (OnLanes == 0 && Reserved > 0) ? 1 : 0;
          WaitOnPedestrians += (OnLanes == 0 && Reserved == 0 && Peds > 0) ? 1 : 0;
          WaitClear += (OnLanes == 0 && Reserved == 0 && Peds == 0) ? 1 : 0;
          if (WaitSamples.Num() < MaxSamples)
          {
            WaitSamples.Add(FString::Printf(
                TEXT("zone %d %s period %d/%d PTR %.2f: %d vehicles (%d recycled) and %d reservations on %d "
                     "closing lanes, %d pedestrians on %d crosswalks"),
                F.ZoneIndex, F.bHasTrafficLights ? TEXT("signal") : TEXT("stop"), int32(F.CurrentPeriodIndex),
                F.Periods.Num(), PTR, OnLanes, Recycled, Reserved, NumClosing, Peds, Cur.CrosswalkLanes.Num()));
          }
        }
      });
    }

    // Vehicles: why each stopped one stands still.
    int32 Counts[StallKindNum] = {};
    TArray<FString> Samples[StallKindNum];
    TMap<const FZoneGraphTrafficLaneData *, int32> HeldReservations;
    int32 NumVehicles = 0, NumCantStop = 0;
    {
      FMassEntityQuery Query(EM.AsShared());
      Query.AddTagRequirement<FMassTrafficVehicleTag>(EMassFragmentPresence::All);
      Query.AddRequirement<FMassTrafficVehicleControlFragment>(EMassFragmentAccess::ReadOnly);
      Query.AddRequirement<FMassZoneGraphLaneLocationFragment>(EMassFragmentAccess::ReadOnly);
      Query.AddRequirement<FAgentRadiusFragment>(EMassFragmentAccess::ReadOnly);
      Query.AddRequirement<FTransformFragment>(EMassFragmentAccess::ReadOnly);
      Query.AddRequirement<FMassTrafficRandomFractionFragment>(EMassFragmentAccess::ReadOnly,
                                                              EMassFragmentPresence::Optional);
      Query.AddRequirement<FMassTrafficObstacleAvoidanceFragment>(EMassFragmentAccess::ReadOnly,
                                                                 EMassFragmentPresence::Optional);
      Query.AddRequirement<FMassTrafficNextVehicleFragment>(EMassFragmentAccess::ReadOnly,
                                                           EMassFragmentPresence::Optional);
      Query.AddRequirement<FMassTrafficVehicleLaneChangeFragment>(EMassFragmentAccess::ReadOnly,
                                                                 EMassFragmentPresence::Optional);
      FMassExecutionContext Ctx(EM, 0.0f);
      Query.ForEachEntityChunk(Ctx, [&](FMassExecutionContext &C)
      {
        const TConstArrayView<FMassTrafficVehicleControlFragment> Controls =
            C.GetFragmentView<FMassTrafficVehicleControlFragment>();
        const TConstArrayView<FMassZoneGraphLaneLocationFragment> Locs =
            C.GetFragmentView<FMassZoneGraphLaneLocationFragment>();
        const TConstArrayView<FAgentRadiusFragment> Radii = C.GetFragmentView<FAgentRadiusFragment>();
        const TConstArrayView<FTransformFragment> Xforms = C.GetFragmentView<FTransformFragment>();
        const TConstArrayView<FMassTrafficRandomFractionFragment> Randoms =
            C.GetFragmentView<FMassTrafficRandomFractionFragment>();
        const TConstArrayView<FMassTrafficObstacleAvoidanceFragment> Avoids =
            C.GetFragmentView<FMassTrafficObstacleAvoidanceFragment>();
        const TConstArrayView<FMassTrafficNextVehicleFragment> Nexts =
            C.GetFragmentView<FMassTrafficNextVehicleFragment>();
        const TConstArrayView<FMassTrafficVehicleLaneChangeFragment> LaneChanges =
            C.GetFragmentView<FMassTrafficVehicleLaneChangeFragment>();
        for (int32 i = 0; i < C.GetNumEntities(); ++i)
        {
          ++NumVehicles;
          const FMassTrafficVehicleControlFragment &Ctrl = Controls[i];
          const FMassZoneGraphLaneLocationFragment &Loc = Locs[i];
          if (Ctrl.bCantStopAtLaneExit && Ctrl.NextLane != nullptr)
          {
            ++NumCantStop;
            ++HeldReservations.FindOrAdd(Ctrl.NextLane);
          }
          if (Ctrl.Speed > 50.0f)
          {
            ++Counts[StallMoving];
            continue;
          }
          const float Radius = Radii[i].Radius;
          const float RandomFraction = Randoms.IsEmpty() ? 0.5f : float(Randoms[i].RandomFraction);
          const float DistLeft = Loc.LaneLength - (Loc.DistanceAlongLane + Radius);
          const float DistToNext = Avoids.IsEmpty() ? TNumericLimits<float>::Max() : Avoids[i].DistanceToNext;
          const float DistToObstacle =
              Avoids.IsEmpty() ? TNumericLimits<float>::Max() : Avoids[i].DistanceToCollidingObstacle;
          bool bFollowing = false;
          if (!Nexts.IsEmpty() && Nexts[i].HasNextVehicle() && DistToNext < 1500.0f)
          {
            const FMassEntityHandle NextHandle = Nexts[i].GetNextVehicle();
            if (EM.IsEntityActive(NextHandle))
            {
              const FMassEntityView NextView(EM, NextHandle);
              if (const FMassZoneGraphLaneLocationFragment *NextLoc =
                      NextView.GetFragmentDataPtr<FMassZoneGraphLaneLocationFragment>())
              {
                bFollowing = (NextLoc->LaneHandle == Loc.LaneHandle);
              }
            }
          }
          EStallKind Kind = StallOther;
          FString Detail;
          if (bFollowing)
          {
            Kind = StallFollowing;
          }
          else if (DistLeft < 2000.0f)
          {
            bool bRequestDifferent = false, bCantStop = Ctrl.bCantStopAtLaneExit, bBeyond = false;
            bool bNoNext = false, bNoRoom = false;
            const bool bMustStop = UE::MassTraffic::ShouldStopAtLaneExit(
                Loc.DistanceAlongLane, Ctrl.Speed, Radius, RandomFraction, Loc.LaneLength, Ctrl.NextLane,
                Settings->MinimumDistanceToNextVehicleRange, EM, bRequestDifferent, bCantStop, bBeyond, bNoNext,
                bNoRoom, Settings->StandardTrafficPrepareToStopSeconds);
            Kind = bNoNext ? StallLaneEndNoNextLane
                           : (bNoRoom ? StallLaneEndNoRoom : (bMustStop ? StallLaneEndClosed : StallLaneEndGo));
            const FZoneGraphTrafficLaneData *Next = Ctrl.NextLane;
            const FZoneGraphTrafficLaneData *Post =
                (Next != nullptr && !Next->NextLanes.IsEmpty()) ? Next->NextLanes[0] : nullptr;
            const FStallLaneOwner *Owner = Next != nullptr ? Owners.Find(Next) : nullptr;
            Detail = FString::Printf(
                TEXT("next lane %d %s (zone %d %s period %d/%d mask 0x%x PTR %.1f)"),
                Next != nullptr ? Next->LaneHandle.Index : -1, LaneStateText(Next),
                Owner != nullptr ? Owner->ZoneIndex : -1,
                Owner != nullptr ? (Owner->bHasTrafficLights ? TEXT("signal") : TEXT("stop")) : TEXT("-"),
                Owner != nullptr ? Owner->CurrentPeriod : -1, Owner != nullptr ? Owner->NumPeriods : 0,
                Owner != nullptr ? Owner->PeriodMask : 0u, Owner != nullptr ? Owner->PeriodTimeRemaining : 0.0f);
            if (Post != nullptr)
            {
              Detail += FString::Printf(
                  TEXT(", then lane %d: length %.1f m, space %.1f m (%.1f m from its start), %d vehicles, "
                       "tail %d, reserved %d, next lane space taken %.1f m"),
                  Post->LaneHandle.Index, Post->Length / 100.0f, Post->SpaceAvailable / 100.0f,
                  Post->SpaceAvailableFromStartOfLaneForVehicle(EM, true, false) / 100.0f,
                  int32(Post->NumVehiclesOnLane), Post->TailVehicle.IsSet() ? 1 : 0,
                  int32(Post->NumReservedVehiclesOnLane),
                  FMath::Max(Next->Length - Next->SpaceAvailable, 0.0f) / 100.0f);
            }
          }
          else if (DistToObstacle < 2000.0f)
          {
            Kind = StallObstacle;
            Detail = FString::Printf(TEXT("obstacle %.1f m, %.1f s"), DistToObstacle / 100.0f,
                                     Avoids[i].TimeToCollidingObstacle);
          }
          // Every vehicle MassTraffic measures the distance to next against (MassTrafficUpdate-
          // DistanceToNearestObstacleProcessor), with its lane, gap, speed and lane change side.
          // Lane change and merging ghost references are scaled the way MassTraffic scales them;
          // "mutual" marks one that references this vehicle back.
          if ((Kind == StallOther || Kind == StallObstacle) && !Nexts.IsEmpty() &&
              Samples[Kind].Num() < MaxSamples)
          {
            const FMassEntityHandle Self = C.GetEntity(i);
            const FTransform &SelfXf = Xforms[i].GetTransform();
            const bool bOwnLaneChange = !LaneChanges.IsEmpty() && LaneChanges[i].IsLaneChangeInProgress();
            Detail += FString::Printf(TEXT("%sown lane change %d"), Detail.IsEmpty() ? TEXT("") : TEXT(", "),
                                      LaneChanges.IsEmpty() ? -1 : int32(LaneChanges[i].LaneChangeSide));
            auto AddRef = [&](const TCHAR *Label, const FMassEntityHandle Ref, const bool bScaled)
            {
              if (!Ref.IsSet())
              {
                return;
              }
              if (!EM.IsEntityActive(Ref))
              {
                Detail += FString::Printf(TEXT(", %s e%d inactive"), Label, Ref.Index);
                return;
              }
              const FMassEntityView V(EM, Ref);
              const FTransformFragment *T = V.GetFragmentDataPtr<FTransformFragment>();
              const FAgentRadiusFragment *R = V.GetFragmentDataPtr<FAgentRadiusFragment>();
              if (T == nullptr || R == nullptr)
              {
                Detail += FString::Printf(TEXT(", %s e%d without transform"), Label, Ref.Index);
                return;
              }
              const FMassZoneGraphLaneLocationFragment *L = V.GetFragmentDataPtr<FMassZoneGraphLaneLocationFragment>();
              const FMassTrafficVehicleControlFragment *VC = V.GetFragmentDataPtr<FMassTrafficVehicleControlFragment>();
              const FMassTrafficVehicleLaneChangeFragment *VLC =
                  V.GetFragmentDataPtr<FMassTrafficVehicleLaneChangeFragment>();
              const FMassTrafficNextVehicleFragment *VN = V.GetFragmentDataPtr<FMassTrafficNextVehicleFragment>();
              const FVector OtherPos = T->GetTransform().GetLocation();
              const float Dist = FVector::Distance(SelfXf.GetLocation(), OtherPos);
              float Gap = FMath::Max(Dist - R->Radius - Radius, 0.0f);
              if (bScaled)
              {
                const float Dot = FMath::Clamp(
                    FVector::DotProduct((OtherPos - SelfXf.GetLocation()).GetSafeNormal(),
                                        SelfXf.GetUnitAxis(EAxis::X)),
                    0.0f, 1.0f);
                Gap *= FMath::Lerp(Dot, 1.0f, FMath::Clamp(FMath::GetRangePct(1000.0f, 2500.0f, Dist), 0.0f, 1.0f));
              }
              bool bMutual = false;
              if (VN != nullptr)
              {
                bMutual = VN->GetNextVehicle() == Self || VN->NextVehicle_MergingLaneGhost == Self ||
                          VN->NextVehicle_SplittingLaneGhost == Self;
                for (int32 k = 0; k < VN->NextVehicles_LaneChange.Max() && !bMutual; ++k)
                {
                  const FMassEntityHandle Back = VN->NextVehicles_LaneChange[k];
                  bMutual = Back == Self;
                }
              }
              Detail += FString::Printf(
                  TEXT(", %s e%d lane %d (%.1f m before its end) gap %.1f m v %.2f m/s lane change %d%s%s%s"), Label,
                  Ref.Index, L != nullptr ? L->LaneHandle.Index : -1,
                  L != nullptr ? (L->LaneLength - L->DistanceAlongLane) / 100.0f : -1.0f, Gap / 100.0f,
                  VC != nullptr ? VC->Speed / 100.0f : -1.0f, VLC != nullptr ? int32(VLC->LaneChangeSide) : -1,
                  V.HasTag<FMassTrafficRecyclableVehicleTag>() ? TEXT(" recyclable") : TEXT(""),
                  V.HasTag<FMassTrafficVehicleTag>() ? TEXT("") : TEXT(" not a traffic vehicle"),
                  bMutual ? TEXT(" mutual") : TEXT(""));
            };
            const FMassTrafficNextVehicleFragment &N = Nexts[i];
            AddRef(TEXT("next"), N.GetNextVehicle(), bOwnLaneChange);
            for (int32 k = 0; k < N.NextVehicles_LaneChange.Max(); ++k)
            {
              AddRef(TEXT("lane change next"), N.NextVehicles_LaneChange[k], true);
            }
            AddRef(TEXT("splitting ghost"), N.NextVehicle_SplittingLaneGhost, false);
            AddRef(TEXT("merging ghost"), N.NextVehicle_MergingLaneGhost, true);
          }
          ++Counts[Kind];
          if (Kind != StallFollowing && Samples[Kind].Num() < MaxSamples)
          {
            const FVector P = Xforms[i].GetTransform().GetLocation();
            Samples[Kind].Add(FString::Printf(
                TEXT("e%d at (%.1f, %.1f) lane %d, %.1f m before its end, v %.2f m/s, gap to next %.1f m, "
                     "can't stop %d: %s"),
                C.GetEntity(i).Index, P.X / 100.0, P.Y / 100.0, Loc.LaneHandle.Index, DistLeft / 100.0f,
                Ctrl.Speed / 100.0f, DistToNext < 1.0e6f ? DistToNext / 100.0f : -1.0f,
                Ctrl.bCantStopAtLaneExit ? 1 : 0, *Detail));
          }
        }
      });
    }

    // Recycled vehicles stay linked into their lane until something relocates them.
    int32 NumRecyclable = 0, RecyclableOnIntersection = 0, RecyclableCantStop = 0;
    {
      FMassEntityQuery Query(EM.AsShared());
      Query.AddTagRequirement<FMassTrafficRecyclableVehicleTag>(EMassFragmentPresence::All);
      Query.AddRequirement<FMassTrafficVehicleControlFragment>(EMassFragmentAccess::ReadOnly);
      FMassExecutionContext Ctx(EM, 0.0f);
      Query.ForEachEntityChunk(Ctx, [&](FMassExecutionContext &C)
      {
        const TConstArrayView<FMassTrafficVehicleControlFragment> Controls =
            C.GetFragmentView<FMassTrafficVehicleControlFragment>();
        NumRecyclable += C.GetNumEntities();
        for (const FMassTrafficVehicleControlFragment &Ctrl : Controls)
        {
          RecyclableOnIntersection += Ctrl.CurrentLaneConstData.bIsIntersectionLane ? 1 : 0;
          RecyclableCantStop += Ctrl.bCantStopAtLaneExit ? 1 : 0;
        }
      });
    }

    // Lanes whose counters disagree with the vehicles on them.
    int32 NumLanes = 0, LeakedSpaceLanes = 0, CountMismatchLanes = 0, ReservedLanes = 0, OrphanReservations = 0;
    int32 ClosedIntersectionLanes = 0, UnownedClosedLanes = 0;
    double LeakedMetres = 0.0;
    TArray<FString> LaneSamples;
    for (const FMassTrafficZoneGraphData &Data : TrafficSub->GetTrafficZoneGraphData())
    {
      for (const FZoneGraphTrafficLaneData &Lane : Data.TrafficLaneDataArray)
      {
        ++NumLanes;
        const bool bNoVehicles = (Lane.NumVehiclesOnLane == 0 && !Lane.TailVehicle.IsSet());
        if (bNoVehicles && Lane.SpaceAvailable < Lane.Length - 1.0f)
        {
          ++LeakedSpaceLanes;
          LeakedMetres += (Lane.Length - Lane.SpaceAvailable) / 100.0;
          if (LaneSamples.Num() < MaxSamples)
          {
            LaneSamples.Add(FString::Printf(TEXT("lane %d is empty but has %.1f of %.1f m free"),
                                            Lane.LaneHandle.Index, Lane.SpaceAvailable / 100.0f,
                                            Lane.Length / 100.0f));
          }
        }
        if ((Lane.NumVehiclesOnLane == 0) != !Lane.TailVehicle.IsSet())
        {
          ++CountMismatchLanes;
        }
        if (Lane.NumReservedVehiclesOnLane > 0)
        {
          ++ReservedLanes;
          const int32 Held = HeldReservations.FindRef(&Lane);
          if (int32(Lane.NumReservedVehiclesOnLane) > Held)
          {
            OrphanReservations += int32(Lane.NumReservedVehiclesOnLane) - Held;
            if (LaneSamples.Num() < 2 * MaxSamples)
            {
              LaneSamples.Add(FString::Printf(TEXT("lane %d has %d reservations, %d held by vehicles"),
                                              Lane.LaneHandle.Index, int32(Lane.NumReservedVehiclesOnLane),
                                              Held));
            }
          }
        }
        if (Lane.ConstData.bIsIntersectionLane && !Lane.bIsOpen)
        {
          ++ClosedIntersectionLanes;
          UnownedClosedLanes += Owners.Contains(&Lane) ? 0 : 1;
        }
      }
    }

    UE_LOG(LogCarlaCitySample, Log,
           TEXT("TrafficStall t=%.1f: %d traffic vehicles (%d recyclable: %d on an intersection lane, %d holding "
                "a reservation), %d moving, %d queued, %d at a closed or closing lane, %d with no room after the "
                "intersection, %d with no next lane, %d at a lane end MassTraffic would leave, %d braking for an "
                "obstacle, %d stopped elsewhere; %d hold a reservation"),
           Now, NumVehicles, NumRecyclable, RecyclableOnIntersection, RecyclableCantStop, Counts[StallMoving], Counts[StallFollowing], Counts[StallLaneEndClosed],
           Counts[StallLaneEndNoRoom], Counts[StallLaneEndNoNextLane], Counts[StallLaneEndGo],
           Counts[StallObstacle], Counts[StallOther], NumCantStop);
    UE_LOG(LogCarlaCitySample, Log,
           TEXT("TrafficStall t=%.1f: %d signal and %d stop intersections, %d signal and %d stop waiting to "
                "advance (on vehicles %d, %d of them on a recycled vehicle, on reservations %d, on pedestrians %d, "
                "clear %d), %d signal held > 600 s"),
           Now, NumSignal, NumStop, SignalWaiting, StopWaiting, WaitOnVehicles, WaitOnRecycled, WaitOnReservations,
           WaitOnPedestrians, WaitClear, SignalHeld);
    UE_LOG(LogCarlaCitySample, Log,
           TEXT("TrafficStall t=%.1f: %d lanes, %d empty with space missing (%.1f m), %d with vehicle count and "
                "tail disagreeing, %d reserved (%d reservations no vehicle holds), %d closed intersection lanes "
                "(%d in no period)"),
           Now, NumLanes, LeakedSpaceLanes, LeakedMetres, CountMismatchLanes, ReservedLanes, OrphanReservations,
           ClosedIntersectionLanes, UnownedClosedLanes);
    for (int32 K = StallLaneEndClosed; K < StallKindNum; ++K)
    {
      for (const FString &S : Samples[K])
      {
        UE_LOG(LogCarlaCitySample, Log, TEXT("TrafficStall   [%s] %s"), StallKindNames[K], *S);
      }
    }
    for (const FString &S : WaitSamples)
    {
      UE_LOG(LogCarlaCitySample, Log, TEXT("TrafficStall   [intersection waiting] %s"), *S);
    }
    for (const FString &S : LaneSamples)
    {
      UE_LOG(LogCarlaCitySample, Log, TEXT("TrafficStall   [lane] %s"), *S);
    }
  }

  static FAutoConsoleCommandWithWorldAndArgs CmdCarlaDumpTrafficStall(
      TEXT("carla.MassBridge.DumpTrafficStall"),
      TEXT("Log why stopped MassTraffic vehicles stand still (MassTraffic's own lane-exit rule), which "
           "intersections wait to advance and on what, and which lane counters disagree with the vehicles on "
           "the lanes. Reads only. Argument: sample lines per category (default 6)."),
      FConsoleCommandWithWorldAndArgsDelegate::CreateStatic(&DumpTrafficStall));
}

UCarlaTrafficLightActuationProcessor::UCarlaTrafficLightActuationProcessor()
    : IntersectionQuery(*this)
{
    ExecutionFlags = static_cast<int32>(EProcessorExecutionFlags::All);
    ProcessingPhase = EMassProcessingPhase::EndPhysics;
    bRequiresGameThreadExecution = true;
    ExecutionOrder.ExecuteInGroup = UE::MassTraffic::ProcessorGroupNames::EndPhysicsIntersectionBehavior;
    ExecutionOrder.ExecuteBefore.Add(UMassTrafficUpdateIntersectionsProcessor::StaticClass()->GetFName());
}

void UCarlaTrafficLightActuationProcessor::ConfigureQueries(
    const TSharedRef<FMassEntityManager> &EntityManager)
{
    IntersectionQuery.AddRequirement<FMassTrafficIntersectionFragment>(EMassFragmentAccess::ReadWrite);
}

void UCarlaTrafficLightActuationProcessor::Execute(FMassEntityManager &EntityManager,
                                                   FMassExecutionContext &Context)
{
    UWorld *World = GetWorld();
    if (World == nullptr)
    {
        return;
    }
    const int32 SyncMode = CVarCarlaSyncTrafficLights.GetValueOnGameThread();
    UMassTrafficSubsystem *MassTrafficSub = World->GetSubsystem<UMassTrafficSubsystem>();
    const bool bMassVehiclesActive =
        (MassTrafficSub != nullptr && MassTrafficSub->HasTrafficVehicleAgents());

    // The CARLA -> Mass paths hold PeriodTimeRemaining at 3600 s: Mode 2, and Mode 1 while
    // MassTraffic has no vehicles, which is the case for the first frames after startup. Once
    // MassTraffic drives its own periods again, a held value made Epic's state machine wait an
    // hour, every queue behind a closed lane stopped, and Mode 1 traffic stalled within minutes
    // (KNOWN-LIMITATIONS 1.6). Epic's periods last seconds, so anything above
    // kHeldPeriodThreshold is a leftover hold. RestartIntersection is Epic's own start-up
    // reset: it closes every lane of every period and resumes the cycle after 1 s, so lanes
    // CARLA opened never stay open beside the period Epic resumes.
    if (SyncMode != 2 && bMassVehiclesActive)
    {
        constexpr float kHeldPeriodThreshold = 600.0f;
        UMassCrowdSubsystem *CrowdForRelease = World->GetSubsystem<UMassCrowdSubsystem>();
        int32 Released = 0;
        IntersectionQuery.ForEachEntityChunk(Context,
            [&Released, CrowdForRelease](FMassExecutionContext &ChunkCtx)
            {
                const TArrayView<FMassTrafficIntersectionFragment> Frags =
                    ChunkCtx.GetMutableFragmentView<FMassTrafficIntersectionFragment>();
                for (FMassTrafficIntersectionFragment &Frag : Frags)
                {
                    if (Frag.bHasTrafficLights && !Frag.Periods.IsEmpty() &&
                        float(Frag.PeriodTimeRemaining) > kHeldPeriodThreshold)
                    {
                        Frag.RestartIntersection(CrowdForRelease);
                        ++Released;
                    }
                }
            });
        if (Released > 0)
        {
            ReleasedHeldPeriods += Released;
            UE_LOG(LogCarlaCitySample, Log,
                   TEXT("CarlaTrafficLightActuation: restarted %d intersections held by the CARLA -> Mass "
                        "mode (%d in total)"),
                   Released, ReleasedHeldPeriods);
        }
    }
    if (SyncMode <= 0)
    {
        return;
    }
    if (SyncMode == 1 && CVarCarlaActuateSignalisedIntersections.GetValueOnGameThread() == 0)
    {
        return;
    }
    if (!bMassVehiclesActive)
    {
        return;
    }

    if (SyncMode == 2)
    {
        // CARLA -> Mass mode: hold PeriodTimeRemaining far above zero before
        // UMassTrafficUpdateIntersectionsProcessor runs so Epic's internal period
        // state machine never advances periods or flips vehicle/crosswalk lanes
        // behind CARLA's signal controllers.
        IntersectionQuery.ForEachEntityChunk(Context,
            [](FMassExecutionContext &ChunkCtx)
            {
                const TArrayView<FMassTrafficIntersectionFragment> Frags =
                    ChunkCtx.GetMutableFragmentView<FMassTrafficIntersectionFragment>();
                for (int32 i = 0; i < ChunkCtx.GetNumEntities(); ++i)
                {
                    FMassTrafficIntersectionFragment &Frag = Frags[i];
                    if (Frag.bHasTrafficLights && !Frag.Periods.IsEmpty())
                    {
                        Frag.PeriodTimeRemaining = 3600.0f;
                    }
                }
            });
        return;
    }

    if (ActuatedWorld.Get() != World)
    {
        RepairedIntersections.Reset();
        ExpiredPeriodSeconds.Reset();
        ActuatedWorld = World;
    }

    if (UMassTrafficSettings *Settings = GetMutableDefault<UMassTrafficSettings>())
    {
        if (Settings->StandardTrafficPrepareToStopSeconds < 3.0f)
        {
            Settings->StandardTrafficPrepareToStopSeconds = 3.0f;
        }
    }

    // MassTrafficMovement clears NewCurrentLane.bIsVehicleReadyToUseLane during
    // PrePhysics/DuringPhysics whenever a Mass vehicle enters a lane. Setting it
    // here in EndPhysics immediately before UMassTrafficUpdateIntersectionsProcessor
    // ensures signalised intersections never skip their 3 s Yellow clearance period
    // or strobe through empty phases in 1 frame under light traffic.
    const float ClearanceTimeout = CVarCarlaIntersectionClearanceTimeout.GetValueOnGameThread();
    const float DeltaSeconds = Context.GetDeltaTimeSeconds();
    UMassCrowdSubsystem *Crowd = World->GetSubsystem<UMassCrowdSubsystem>();
    IntersectionQuery.ForEachEntityChunk(Context,
        [this, ClearanceTimeout, DeltaSeconds, Crowd](FMassExecutionContext &ChunkCtx)
        {
            const TArrayView<FMassTrafficIntersectionFragment> Frags =
                ChunkCtx.GetMutableFragmentView<FMassTrafficIntersectionFragment>();
            for (int32 i = 0; i < ChunkCtx.GetNumEntities(); ++i)
            {
                FMassTrafficIntersectionFragment &Frag = Frags[i];
                if (!Frag.bHasTrafficLights || Frag.Periods.IsEmpty())
                {
                    continue;
                }
                const FMassEntityHandle Entity = ChunkCtx.GetEntity(i);
                if (!RepairedIntersections.Contains(Entity))
                {
                    RepairRetimedIntersectionPeriods(Frag);
                    RepairedIntersections.Add(Entity);
                }
                // MassTraffic starts the next period only once the vehicle lanes that
                // close next hold no vehicle and no reservation and the current
                // period's crosswalks hold no pedestrian (IsIntersectionClear in
                // MassTrafficUpdateIntersectionsProcessor.cpp), and waits without limit.
                if (ClearanceTimeout > 0.0f && Crowd != nullptr)
                {
                    float &Expired = ExpiredPeriodSeconds.FindOrAdd(Entity);
                    Expired = (Frag.PeriodTimeRemaining <= 0.0f) ? Expired + DeltaSeconds : 0.0f;
                    if (Expired > ClearanceTimeout)
                    {
                        constexpr EMassTrafficIntersectionVehicleLaneType Closing =
                            EMassTrafficIntersectionVehicleLaneType::VehicleLane_ClosedInNextPeriod;
                        const FMassTrafficPeriod &Period = Frag.GetCurrentPeriod();
                        const int32 NumClosing = Period.NumVehicleLanes(Closing);
                        int32 OnLanes = 0;
                        int32 Reserved = 0;
                        for (int32 L = 0; L < NumClosing; ++L)
                        {
                            if (const FZoneGraphTrafficLaneData *Lane = Period.GetVehicleLane(L, Closing))
                            {
                                OnLanes += Lane->NumVehiclesOnLane;
                                Reserved += Lane->NumReservedVehiclesOnLane;
                            }
                        }
                        int32 Pedestrians = 0;
                        for (const int32 Crosswalk : Period.CrosswalkLanes)
                        {
                            if (const FCrowdTrackingLaneData *Tracking = Crowd->GetCrowdTrackingLaneData(
                                    FZoneGraphLaneHandle(Crosswalk, Frag.ZoneGraphDataHandle)))
                            {
                                Pedestrians += Tracking->NumEntitiesOnLane;
                            }
                        }
                        ++ForcedPeriodAdvances;
                        if (ForcedPeriodAdvances <= 50 || ForcedPeriodAdvances % 100 == 0)
                        {
                            UE_LOG(LogCarlaCitySample, Log,
                                   TEXT("CarlaTrafficLightActuation: intersection zone %d waited %.1f s for its "
                                        "closing lanes and crosswalks to clear (%d vehicles and %d reservations "
                                        "on the %d closing lanes, %d pedestrians on the %d crosswalks); "
                                        "starting the next period (forced advance %d)"),
                                   Frag.ZoneIndex, Expired, OnLanes, Reserved, NumClosing, Pedestrians,
                                   Period.CrosswalkLanes.Num(), ForcedPeriodAdvances);
                        }
                        Frag.AdvancePeriod();
                        Frag.ApplyLanesActionToCurrentPeriod(EMassTrafficPeriodLanesAction::Open,
                                                             EMassTrafficPeriodLanesAction::HardClose,
                                                             Crowd, false);
                        Frag.UpdateTrafficLightsForCurrentPeriod();
                        Frag.AddTimeRemainingToCurrentPeriod();
                        Expired = 0.0f;
                    }
                }
                for (FMassTrafficPeriod &Period : Frag.Periods)
                {
                    for (FZoneGraphTrafficLaneData *Lane : Period.VehicleLanes)
                    {
                        if (Lane != nullptr)
                        {
                            Lane->bIsVehicleReadyToUseLane = true;
                        }
                    }
                }
            }
        });
}

UCarlaTrafficLightSyncProcessor::UCarlaTrafficLightSyncProcessor()
    : IntersectionQuery(*this)
{
    ExecutionFlags = static_cast<int32>(EProcessorExecutionFlags::All);
    ProcessingPhase = EMassProcessingPhase::PostPhysics;
    bRequiresGameThreadExecution = true;
}

void UCarlaTrafficLightSyncProcessor::ConfigureQueries(
    const TSharedRef<FMassEntityManager> &EntityManager)
{
    IntersectionQuery.AddRequirement<FMassTrafficIntersectionFragment>(EMassFragmentAccess::ReadWrite);
    IntersectionQuery.AddRequirement<FTransformFragment>(EMassFragmentAccess::ReadOnly);
}

void UCarlaTrafficLightSyncProcessor::SetManagedGroupsFrozen(bool bFreeze)
{
    if (bGroupsFrozenBySync == bFreeze)
    {
        return;
    }
    for (const TWeakObjectPtr<ATrafficLightGroup> &WeakGroup : ManagedGroups)
    {
        if (ATrafficLightGroup *Group = WeakGroup.Get())
        {
            Group->SetFrozenGroup(bFreeze);
        }
    }
    bGroupsFrozenBySync = bFreeze;
}

void UCarlaTrafficLightSyncProcessor::ApplyDuplicatePoleVisibility(bool bHideDuplicates)
{
    if (bDuplicatesHidden == bHideDuplicates)
    {
        return;
    }
    for (const FSignalBinding &B : Bindings)
    {
        ATrafficLightBase *Light = B.CarlaLight.Get();
        if (!IsValid(Light) || B.TrafficLightIndex == INDEX_NONE)
        {
            continue;
        }
        Light->SetActorHiddenInGame(bHideDuplicates);
        TArray<UPrimitiveComponent *> Primitives;
        Light->GetComponents(Primitives);
        for (UPrimitiveComponent *Prim : Primitives)
        {
            if (IsValid(Prim) && !Prim->IsA<UBoxComponent>())
            {
                Prim->SetCollisionEnabled(
                    bHideDuplicates ? ECollisionEnabled::NoCollision
                                    : ECollisionEnabled::QueryOnly);
            }
        }
    }
    bDuplicatesHidden = bHideDuplicates;
}

void UCarlaTrafficLightSyncProcessor::RestoreCrosswalkTiming()
{
    int32 Restored = 0;
    for (const TPair<FObjectKey, FOriginalControllerTimes> &Pair : OriginalControllerTimes)
    {
        if (UTrafficLightController *C = Pair.Value.Controller.Get())
        {
            C->SetGreenTime(Pair.Value.Green);
            C->SetYellowTime(Pair.Value.Yellow);
            C->SetRedTime(Pair.Value.Red);
            ++Restored;
        }
    }
    if (Restored > 0)
    {
        UE_LOG(LogCarlaCitySample, Log,
               TEXT("CarlaTrafficLightSync: restored the CARLA times of %d light phases"), Restored);
    }
    OriginalControllerTimes.Reset();
}

void UCarlaTrafficLightSyncProcessor::ApplyCrosswalkMinimumGreen()
{
    const float WalkSpeed = CVarCarlaCrosswalkWalkSpeed.GetValueOnGameThread();
    if (WalkSpeed <= 0.0f)
    {
        RestoreCrosswalkTiming();
        return;
    }
    const float Margin = FMath::Max(0.0f, CVarCarlaCrosswalkClearanceMargin.GetValueOnGameThread());

    // Lane -> CARLA lights that control it.
    TMap<const FZoneGraphTrafficLaneData *, TArray<UTrafficLightComponent *, TInlineAllocator<2>>> LaneComps;
    for (const FSignalBinding &B : Bindings)
    {
        UTrafficLightComponent *Comp = B.CarlaComponent.Get();
        if (!IsValid(Comp))
        {
            continue;
        }
        for (const FZoneGraphTrafficLaneData *Lane : B.ControlledLanes)
        {
            if (Lane != nullptr)
            {
                LaneComps.FindOrAdd(Lane).AddUnique(Comp);
            }
        }
    }

    // One need per crosswalk: the controllers of its crossing approaches, all in one group.
    struct FNeed
    {
        ATrafficLightGroup *Group = nullptr;
        TArray<int32, TInlineAllocator<4>> Conflict;
        double Seconds = 0.0;
    };
    TArray<FNeed> Needs;
    int32 SkippedMixedGroups = 0;
    for (const FBoundIntersectionInfo &Info : BoundIntersections)
    {
        for (const FCrosswalkRecord &Rec : Info.Crosswalks)
        {
            FNeed Need;
            bool bMixed = false;
            for (const FZoneGraphTrafficLaneData *Lane : Rec.ConflictingVehicleLanes)
            {
                const auto *Comps = LaneComps.Find(Lane);
                if (Comps == nullptr)
                {
                    continue;
                }
                for (UTrafficLightComponent *Comp : *Comps)
                {
                    ATrafficLightGroup *G = Comp->GetGroup();
                    UTrafficLightController *C = Comp->GetController();
                    if (G == nullptr || C == nullptr || (Need.Group != nullptr && G != Need.Group))
                    {
                        bMixed = true;
                        continue;
                    }
                    Need.Group = G;
                    const TArray<TObjectPtr<UTrafficLightController>> &Ctrls = G->GetControllers();
                    for (int32 I = 0; I < Ctrls.Num(); ++I)
                    {
                        if (Ctrls[I] == C)
                        {
                            Need.Conflict.AddUnique(I);
                        }
                    }
                }
            }
            if (bMixed)
            {
                ++SkippedMixedGroups;
            }
            else if (Need.Group != nullptr && !Need.Conflict.IsEmpty())
            {
                Need.Seconds = Rec.LengthCm / (100.0 * WalkSpeed) + Margin;
                Needs.Add(MoveTemp(Need));
            }
        }
    }

    auto Cycle = [](const UTrafficLightController *C)
    { return double(C->GetGreenTime()) + C->GetYellowTime() + C->GetRedTime(); };

    // Longest red window of a conflict set: from the end of a conflicting light's
    // yellow (its all-red time) to the next conflicting light's green. Controllers
    // run one at a time in array order; idle ones show red.
    auto BestWindow = [&Cycle](const FNeed &N, int32 &OutPrev, int32 &OutNext)
    {
        const TArray<TObjectPtr<UTrafficLightController>> &Ctrls = N.Group->GetControllers();
        const int32 Num = Ctrls.Num();
        double Best = -1.0;
        for (const int32 K : N.Conflict)
        {
            if (!Ctrls.IsValidIndex(K) || Ctrls[K] == nullptr)
            {
                continue;
            }
            double Window = Ctrls[K]->GetRedTime();
            int32 J = (K + 1) % Num;
            for (int32 Step = 0; Step < Num && !N.Conflict.Contains(J); ++Step)
            {
                Window += (Ctrls[J] != nullptr) ? Cycle(Ctrls[J]) : 0.0;
                J = (J + 1) % Num;
            }
            if (Window > Best)
            {
                Best = Window;
                OutPrev = K;
                OutNext = J;
            }
        }
        return Best;
    };

    TSet<ATrafficLightGroup *> ChangedGroups;
    int32 GreenChanges = 0;
    int32 RedChanges = 0;
    int32 Unserved = 0;
    for (int32 Pass = 0; Pass < 16; ++Pass)
    {
        bool bChanged = false;
        Unserved = 0;
        for (const FNeed &N : Needs)
        {
            const TArray<TObjectPtr<UTrafficLightController>> &Ctrls = N.Group->GetControllers();
            const int32 Num = Ctrls.Num();
            int32 Prev = INDEX_NONE;
            int32 Next = INDEX_NONE;
            const double Deficit = N.Seconds - BestWindow(N, Prev, Next);
            if (Prev == INDEX_NONE || Num <= 0 || Deficit <= 0.01)
            {
                continue;
            }
            ++Unserved;
            // Lengthen the longest green inside the window; with none, the all-red after Prev.
            UTrafficLightController *Target = nullptr;
            for (int32 J = (Prev + 1) % Num, Step = 0; J != Next && Step < Num; J = (J + 1) % Num, ++Step)
            {
                UTrafficLightController *C = Ctrls[J];
                if (C != nullptr && (Target == nullptr || C->GetGreenTime() > Target->GetGreenTime()))
                {
                    Target = C;
                }
            }
            const bool bGreen = (Target != nullptr);
            if (!bGreen)
            {
                Target = Ctrls[Prev];
            }
            if (Target == nullptr)
            {
                continue;
            }
            if (!OriginalControllerTimes.Contains(FObjectKey(Target)))
            {
                FOriginalControllerTimes Orig;
                Orig.Controller = Target;
                Orig.Green = Target->GetGreenTime();
                Orig.Yellow = Target->GetYellowTime();
                Orig.Red = Target->GetRedTime();
                OriginalControllerTimes.Add(FObjectKey(Target), Orig);
            }
            const float Add = float(Deficit) + 0.05f;
            if (bGreen)
            {
                Target->SetGreenTime(Target->GetGreenTime() + Add);
                ++GreenChanges;
            }
            else
            {
                Target->SetRedTime(Target->GetRedTime() + Add);
                ++RedChanges;
            }
            ChangedGroups.Add(N.Group);
            bChanged = true;
        }
        if (!bChanged)
        {
            break;
        }
    }

    double LongestCycle = 0.0;
    for (ATrafficLightGroup *G : ChangedGroups)
    {
        double Total = 0.0;
        for (const TObjectPtr<UTrafficLightController> &C : G->GetControllers())
        {
            Total += (C != nullptr) ? Cycle(C) : 0.0;
        }
        LongestCycle = FMath::Max(LongestCycle, Total);
    }
    UE_LOG(LogCarlaCitySample, Log,
           TEXT("CarlaTrafficLightSync: pedestrian minimum green for %d crosswalk lanes: lengthened %d "
                "greens and %d all-red times in %d groups (longest cycle now %.1f s), %d still short, "
                "%d skipped (approaches in several groups)"),
           Needs.Num(), GreenChanges, RedChanges, ChangedGroups.Num(), LongestCycle, Unserved,
           SkippedMixedGroups);
}

void UCarlaTrafficLightSyncProcessor::RebuildBindingsIfNeeded(
    UWorld *World,
    FMassEntityManager &EntityManager,
    FMassExecutionContext &Context)
{
    const UZoneGraphSubsystem *ZoneGraphSub = World->GetSubsystem<UZoneGraphSubsystem>();
    if (ZoneGraphSub == nullptr)
    {
        return;
    }

    if (BoundWorld.Get() != World)
    {
        ++BindingsGeneration;
        OriginalControllerTimes.Reset();
        Bindings.Reset();
        BoundIntersections.Reset();
        ManagedGroups.Reset();
        ResizedTriggerBoxes.Reset();
        BoxStopPoints.Reset();
        BoundWorld = World;
        BoundCarlaLightCount = 0;
        BoundMassIntersectionCount = 0;
        LastRebuildAttemptTime = -10.0;
        bGroupsFrozenBySync = false;
        bDuplicatesHidden = false;
    }

    int32 LiveCarlaLights = 0;
    for (TActorIterator<ATrafficLightBase> It(World); It; ++It)
    {
        if (IsValid(*It) && !IsStopSignHelper(*It))
        {
            ++LiveCarlaLights;
        }
    }

    int32 LiveMassIntersections = 0;
    IntersectionQuery.ForEachEntityChunk(Context,
        [&LiveMassIntersections](FMassExecutionContext &ChunkCtx)
        {
            const TConstArrayView<FMassTrafficIntersectionFragment> Frags =
                ChunkCtx.GetFragmentView<FMassTrafficIntersectionFragment>();
            for (int32 i = 0; i < ChunkCtx.GetNumEntities(); ++i)
            {
                if (Frags[i].bHasTrafficLights && !Frags[i].Periods.IsEmpty())
                {
                    ++LiveMassIntersections;
                }
            }
        });

    if (LiveCarlaLights == 0 || LiveMassIntersections == 0)
    {
        return;
    }

    const bool bCountsMatch =
        (LiveCarlaLights == BoundCarlaLightCount &&
         LiveMassIntersections == BoundMassIntersectionCount &&
         Bindings.Num() > 0);
    if (bCountsMatch)
    {
        return;
    }

    const double Now = World->GetTimeSeconds();
    if (Now - LastRebuildAttemptTime < 1.0)
    {
        return;
    }
    LastRebuildAttemptTime = Now;

    if (bDuplicatesHidden)
    {
        ApplyDuplicatePoleVisibility(false);
    }
    if (bGroupsFrozenBySync)
    {
        SetManagedGroupsFrozen(false);
    }

    struct FMassLaneSample
    {
        FZoneGraphTrafficLaneData *LanePtr = nullptr;
        FVector StartPos = FVector::ZeroVector;
        FVector Dir2D = FVector::ForwardVector;
        FVector EndPos = FVector::ZeroVector;
        FVector EndDir2D = FVector::ForwardVector;
    };

    struct FMassIntersectionCandidate
    {
        FMassEntityHandle Entity;
        FZoneGraphDataHandle DataHandle;
        FVector Center = FVector::ZeroVector;
        TArray<FMassLaneSample> Lanes;
    };

    TArray<FMassIntersectionCandidate> Intersections;
    Intersections.Reserve(LiveMassIntersections);

    IntersectionQuery.ForEachEntityChunk(Context,
        [&Intersections, ZoneGraphSub](FMassExecutionContext &ChunkCtx)
        {
            const TConstArrayView<FMassTrafficIntersectionFragment> Frags =
                ChunkCtx.GetFragmentView<FMassTrafficIntersectionFragment>();
            const TConstArrayView<FTransformFragment> Transforms =
                ChunkCtx.GetFragmentView<FTransformFragment>();

            for (int32 i = 0; i < ChunkCtx.GetNumEntities(); ++i)
            {
                const FMassTrafficIntersectionFragment &Frag = Frags[i];
                if (!Frag.bHasTrafficLights || Frag.Periods.IsEmpty())
                {
                    continue;
                }
                const FZoneGraphStorage *Storage =
                    ZoneGraphSub->GetZoneGraphStorage(Frag.ZoneGraphDataHandle);
                if (Storage == nullptr)
                {
                    continue;
                }

                FMassIntersectionCandidate Cand;
                Cand.Entity = ChunkCtx.GetEntity(i);
                Cand.DataHandle = Frag.ZoneGraphDataHandle;
                Cand.Center = Transforms[i].GetTransform().GetLocation();

                TSet<FZoneGraphTrafficLaneData *> SeenLanes;
                for (const FMassTrafficPeriod &Period : Frag.Periods)
                {
                    for (FZoneGraphTrafficLaneData *LaneData : Period.VehicleLanes)
                    {
                        if (LaneData == nullptr || SeenLanes.Contains(LaneData))
                        {
                            continue;
                        }
                        FVector StartPos, Dir2D, EndPos, EndDir2D;
                        if (GetZoneLaneStartEndAndDirs(*Storage, LaneData->LaneHandle.Index,
                                                       StartPos, Dir2D, EndPos, EndDir2D))
                        {
                            SeenLanes.Add(LaneData);
                            Cand.Lanes.Add(FMassLaneSample{LaneData, StartPos, Dir2D, EndPos, EndDir2D});
                        }
                    }
                }
                if (Cand.Lanes.Num() > 0)
                {
                    Intersections.Add(MoveTemp(Cand));
                }
            }
        });

    ++BindingsGeneration;
    Bindings.Reset();
    BoundIntersections.Reset();
    ManagedGroups.Reset();

    int32 DirectLightMatches = 0;
    int32 LaneStateMatches = 0;
    int32 UnmatchedCarlaLights = 0;

    struct FPendingCarlaLightMatch
    {
        ATrafficLightBase *CarlaLight = nullptr;
        UTrafficLightComponent *Comp = nullptr;
        int32 IntersectionIdx = INDEX_NONE;
        int32 DirectPoleFallbackLightIdx = INDEX_NONE;
        TArray<FApproachBoxSample> BoxSamples;
        FVector MeanBoxPos = FVector::ZeroVector;
        FVector MeanBoxDir2D = FVector::ForwardVector;
    };

    TArray<FPendingCarlaLightMatch> PendingMatches;
    TMap<int32, TArray<int32>> MatchesByIntersection;

    for (TActorIterator<ATrafficLightBase> It(World); It; ++It)
    {
        ATrafficLightBase *CarlaLight = *It;
        if (!IsValid(CarlaLight) || IsStopSignHelper(CarlaLight))
        {
            continue;
        }
        UTrafficLightComponent *Comp = CarlaLight->GetTrafficLightComponent();
        if (Comp == nullptr)
        {
            continue;
        }

        TArray<FApproachBoxSample> BoxSamples;
        FVector MeanBoxPos, MeanBoxDir2D;
        if (!ExtractApproachSamples(Comp, CarlaLight, BoxSamples, MeanBoxPos, MeanBoxDir2D))
        {
            ++UnmatchedCarlaLights;
            continue;
        }

        int32 BestIntersectionIdx = INDEX_NONE;
        int32 DirectPoleFallbackLightIdx = INDEX_NONE;
        double BestScore = TNumericLimits<double>::Max();

        for (int32 Idx = 0; Idx < Intersections.Num(); ++Idx)
        {
            const FMassIntersectionCandidate &Cand = Intersections[Idx];
            if (FVector::DistSquared2D(MeanBoxPos, Cand.Center) > FMath::Square(12000.0))
            {
                continue;
            }

            for (const FMassLaneSample &Lane : Cand.Lanes)
            {
                for (const FApproachBoxSample &Box : BoxSamples)
                {
                    if (FMath::Abs(Lane.StartPos.Z - Box.Pos.Z) > 1500.0)
                    {
                        continue;
                    }
                    const double Dot = FVector::DotProduct(Box.Dir2D, Lane.Dir2D);
                    if (Dot < 0.65)
                    {
                        continue;
                    }
                    const FVector Delta = Lane.StartPos - Box.Pos;
                    const double ForwardCm = FVector::DotProduct(FVector(Delta.X, Delta.Y, 0.0), Box.Dir2D);
                    if (ForwardCm < -1000.0 || ForwardCm > 7000.0)
                    {
                        continue;
                    }
                    const double LateralCm =
                        FMath::Abs(Box.Dir2D.X * Delta.Y - Box.Dir2D.Y * Delta.X);
                    if (LateralCm > 3000.0)
                    {
                        continue;
                    }
                    const double Score =
                        LateralCm + 0.15 * FMath::Abs(ForwardCm - 500.0) + (1.0 - Dot) * 400.0;
                    if (Score < BestScore)
                    {
                        BestScore = Score;
                        BestIntersectionIdx = Idx;
                    }
                }
            }
        }

        // Fallback for wide avenues or approaches without trigger boxes: match CARLA's pole
        // directly against Epic's authored FMassTrafficLight positions (and intersection centers).
        if (BestIntersectionIdx == INDEX_NONE)
        {
            const FVector PoleLoc = CarlaLight->GetActorLocation();
            double BestPoleDistSq = FMath::Square(8000.0);
            for (int32 Idx = 0; Idx < Intersections.Num(); ++Idx)
            {
                const FMassIntersectionCandidate &Cand = Intersections[Idx];
                if (!EntityManager.IsEntityActive(Cand.Entity))
                {
                    continue;
                }
                const FMassTrafficIntersectionFragment &CandFrag =
                    EntityManager.GetFragmentDataChecked<FMassTrafficIntersectionFragment>(Cand.Entity);
                for (int32 L = 0; L < CandFrag.TrafficLights.Num(); ++L)
                {
                    if (FMath::Abs(PoleLoc.Z - CandFrag.TrafficLights[L].Position.Z) > 2000.0)
                    {
                        continue;
                    }
                    const double D2 = FVector::DistSquared2D(PoleLoc, CandFrag.TrafficLights[L].Position);
                    if (D2 < BestPoleDistSq)
                    {
                        BestPoleDistSq = D2;
                        BestIntersectionIdx = Idx;
                        DirectPoleFallbackLightIdx = L;
                    }
                }
                const double CenterD2 = FVector::DistSquared(PoleLoc, Cand.Center);
                if (CenterD2 < BestPoleDistSq)
                {
                    BestPoleDistSq = CenterD2;
                    BestIntersectionIdx = Idx;
                }
            }
        }

        if (BestIntersectionIdx == INDEX_NONE ||
            !EntityManager.IsEntityActive(Intersections[BestIntersectionIdx].Entity))
        {
            ++UnmatchedCarlaLights;
            continue;
        }

        const int32 MatchIdx = PendingMatches.Add(FPendingCarlaLightMatch{
            CarlaLight, Comp, BestIntersectionIdx, DirectPoleFallbackLightIdx,
            MoveTemp(BoxSamples), MeanBoxPos, MeanBoxDir2D});
        MatchesByIntersection.FindOrAdd(BestIntersectionIdx).Add(MatchIdx);
    }

    // Partition each intersection's vehicle lanes strictly 1-to-1 across the CARLA
    // lights bound to that intersection. At skewed (< 90 deg) junctions such as
    // Small_City_LVL lights 63, 159, and 178, adjacent approach arms meet at
    // 39-59 deg within 20 m; independent per-light box windows claimed both arms
    // and let a red side-street signal overwrite the boulevard's green lanes.
    for (const TPair<int32, TArray<int32>> &GroupPair : MatchesByIntersection)
    {
        const int32 IntersectionIdx = GroupPair.Key;
        const TArray<int32> &MatchIndices = GroupPair.Value;
        const FMassIntersectionCandidate &Matched = Intersections[IntersectionIdx];
        if (!EntityManager.IsEntityActive(Matched.Entity))
        {
            continue;
        }
        FMassTrafficIntersectionFragment &Frag =
            EntityManager.GetFragmentDataChecked<FMassTrafficIntersectionFragment>(Matched.Entity);
        const int32 NumMassLights = Frag.TrafficLights.Num();

        TArray<TSet<FZoneGraphTrafficLaneData *>> PartitionedSets;
        PartitionedSets.SetNum(MatchIndices.Num());

        for (const FMassLaneSample &Lane : Matched.Lanes)
        {
            int32 BestLocalIdx = INDEX_NONE;
            double BestLaneCost = TNumericLimits<double>::Max();

            for (int32 LocalIdx = 0; LocalIdx < MatchIndices.Num(); ++LocalIdx)
            {
                const FPendingCarlaLightMatch &PM = PendingMatches[MatchIndices[LocalIdx]];
                for (const FApproachBoxSample &Box : PM.BoxSamples)
                {
                    if (FMath::Abs(Lane.StartPos.Z - Box.Pos.Z) > 1500.0)
                    {
                        continue;
                    }
                    const double Dot = FVector::DotProduct(Box.Dir2D, Lane.Dir2D);
                    if (Dot < 0.45)
                    {
                        continue;
                    }
                    const FVector Delta = Lane.StartPos - Box.Pos;
                    const double ForwardCm = FVector::DotProduct(FVector(Delta.X, Delta.Y, 0.0), Box.Dir2D);
                    const double LateralCm = FMath::Abs(Box.Dir2D.X * Delta.Y - Box.Dir2D.Y * Delta.X);
                    if (ForwardCm < -1200.0 || ForwardCm > 7500.0 || LateralCm > 3500.0)
                    {
                        continue;
                    }
                    const double Cost =
                        LateralCm + 0.35 * FMath::Abs(ForwardCm - 400.0) + (1.0 - Dot) * 2500.0;
                    if (Cost < BestLaneCost)
                    {
                        BestLaneCost = Cost;
                        BestLocalIdx = LocalIdx;
                    }
                }
            }

            if (BestLocalIdx != INDEX_NONE)
            {
                PartitionedSets[BestLocalIdx].Add(Lane.LanePtr);
            }
        }

        TArray<int32> ChosenMassLights;
        ChosenMassLights.Init(INDEX_NONE, MatchIndices.Num());
        TMap<int32, int32> MassLightClaimCount;

        for (int32 LocalIdx = 0; LocalIdx < MatchIndices.Num(); ++LocalIdx)
        {
            const FPendingCarlaLightMatch &PM = PendingMatches[MatchIndices[LocalIdx]];
            const TSet<FZoneGraphTrafficLaneData *> &ApproachLaneSet = PartitionedSets[LocalIdx];
            int32 ChosenLight = INDEX_NONE;

            if (NumMassLights > 0 && ApproachLaneSet.Num() > 0)
            {
                TArray<int32> ExclusiveHits;
                TArray<int32> SharedHits;
                ExclusiveHits.Init(0, NumMassLights);
                SharedHits.Init(0, NumMassLights);

                for (FMassTrafficPeriod &Period : Frag.Periods)
                {
                    int32 OverlapCount = 0;
                    for (FZoneGraphTrafficLaneData *PLane : Period.VehicleLanes)
                    {
                        if (ApproachLaneSet.Contains(PLane))
                        {
                            ++OverlapCount;
                        }
                    }
                    if (OverlapCount <= 0)
                    {
                        continue;
                    }

                    TArray<int32> GoLightsInPeriod;
                    for (int32 L = 0; L < NumMassLights; ++L)
                    {
                        if (const FMassTrafficLightControl *Ctrl =
                                Period.GetTrafficLightControl(static_cast<int8>(L)))
                        {
                            if ((Ctrl->TrafficLightStateFlags & EMassTrafficLightStateFlags::VehicleGo) !=
                                EMassTrafficLightStateFlags::None)
                            {
                                GoLightsInPeriod.Add(L);
                            }
                        }
                    }
                    if (GoLightsInPeriod.Num() == 1)
                    {
                        ExclusiveHits[GoLightsInPeriod[0]] += OverlapCount;
                    }
                    for (int32 L : GoLightsInPeriod)
                    {
                        SharedHits[L] += OverlapCount;
                    }
                }

                int32 BestExcl = 0;
                for (int32 L = 0; L < NumMassLights; ++L)
                {
                    if (ExclusiveHits[L] > BestExcl)
                    {
                        BestExcl = ExclusiveHits[L];
                        ChosenLight = L;
                    }
                }
                if (ChosenLight == INDEX_NONE)
                {
                    int32 BestShared = 0;
                    double BestDistSq = TNumericLimits<double>::Max();
                    for (int32 L = 0; L < NumMassLights; ++L)
                    {
                        if (SharedHits[L] <= 0)
                        {
                            continue;
                        }
                        const double D2 = FVector::DistSquared2D(
                            Frag.TrafficLights[L].Position, PM.MeanBoxPos);
                        if (SharedHits[L] > BestShared ||
                            (SharedHits[L] == BestShared && D2 < BestDistSq))
                        {
                            BestShared = SharedHits[L];
                            BestDistSq = D2;
                            ChosenLight = L;
                        }
                    }
                }
            }
            else if (PM.DirectPoleFallbackLightIdx != INDEX_NONE &&
                     Frag.TrafficLights.IsValidIndex(PM.DirectPoleFallbackLightIdx))
            {
                ChosenLight = PM.DirectPoleFallbackLightIdx;
            }
            else if (NumMassLights > 0)
            {
                const FVector PoleLoc = PM.CarlaLight->GetActorLocation();
                double BestD2 = FMath::Square(6000.0);
                for (int32 L = 0; L < NumMassLights; ++L)
                {
                    const double D2 = FVector::DistSquared2D(PoleLoc, Frag.TrafficLights[L].Position);
                    if (D2 < BestD2)
                    {
                        BestD2 = D2;
                        ChosenLight = L;
                    }
                }
            }

            ChosenMassLights[LocalIdx] = ChosenLight;
            if (ChosenLight != INDEX_NONE)
            {
                MassLightClaimCount.FindOrAdd(ChosenLight)++;
            }
        }

        // Collect any lanes still unassigned by geometry and assign them via Epic's
        // exclusive single-light periods so sharp turn lanes on skewed sides are never orphaned.
        TSet<FZoneGraphTrafficLaneData *> AllClaimedLanes;
        for (const TSet<FZoneGraphTrafficLaneData *> &Set : PartitionedSets)
        {
            AllClaimedLanes.Append(Set);
        }
        for (int32 LocalIdx = 0; LocalIdx < MatchIndices.Num(); ++LocalIdx)
        {
            const int32 ChosenLight = ChosenMassLights[LocalIdx];
            if (ChosenLight == INDEX_NONE || MassLightClaimCount.FindRef(ChosenLight) != 1)
            {
                continue;
            }
            for (FMassTrafficPeriod &Period : Frag.Periods)
            {
                int32 SoleGo = INDEX_NONE;
                int32 GoCount = 0;
                for (int32 L = 0; L < NumMassLights; ++L)
                {
                    if (const FMassTrafficLightControl *Ctrl =
                            Period.GetTrafficLightControl(static_cast<int8>(L)))
                    {
                        if ((Ctrl->TrafficLightStateFlags & EMassTrafficLightStateFlags::VehicleGo) !=
                            EMassTrafficLightStateFlags::None)
                        {
                            SoleGo = L;
                            ++GoCount;
                        }
                    }
                }
                if (GoCount == 1 && SoleGo == ChosenLight)
                {
                    for (FZoneGraphTrafficLaneData *PLane : Period.VehicleLanes)
                    {
                        if (PLane != nullptr && !AllClaimedLanes.Contains(PLane))
                        {
                            PartitionedSets[LocalIdx].Add(PLane);
                            AllClaimedLanes.Add(PLane);
                        }
                    }
                }
            }
        }

        bool bAnyBoundOnIntersection = false;
        for (int32 LocalIdx = 0; LocalIdx < MatchIndices.Num(); ++LocalIdx)
        {
            const FPendingCarlaLightMatch &PM = PendingMatches[MatchIndices[LocalIdx]];
            FSignalBinding Binding;
            Binding.CarlaLight = PM.CarlaLight;
            Binding.CarlaComponent = PM.Comp;
            Binding.IntersectionEntity = Matched.Entity;
            Binding.TrafficLightIndex = ChosenMassLights[LocalIdx];
            Binding.ControlledLanes = PartitionedSets[LocalIdx].Array();

            if (Binding.TrafficLightIndex != INDEX_NONE)
            {
                ++DirectLightMatches;
            }
            else if (Binding.ControlledLanes.Num() > 0)
            {
                ++LaneStateMatches;
            }
            else
            {
                ++UnmatchedCarlaLights;
                continue;
            }

            bAnyBoundOnIntersection = true;

            // Extend CARLA's 3.0 m trigger box upstream so 50-90 km/h arterial vehicles
            // never slide out the front of the box before stopping.
            for (UBoxComponent *Box : PM.Comp->GetEffectTriggerVolume())
            {
                if (!IsValid(Box))
                {
                    continue;
                }
                const FObjectKey BoxKey(Box);
                // CARLA centres each trigger box 3 m upstream of its signal, the stop
                // line (UTrafficLightComponent::InitializeSign): 1.5 m box half length
                // plus 1.5 m. Record it before the box is resized below.
                if (!BoxStopPoints.Contains(BoxKey))
                {
                    FVector BoxFwd = Box->GetForwardVector();
                    BoxFwd.Z = 0.0;
                    if (BoxFwd.Normalize())
                    {
                        BoxStopPoints.Add(BoxKey, Box->GetComponentLocation() +
                                                      BoxFwd * (Box->GetUnscaledBoxExtent().X + 150.0));
                    }
                }
                if (const FVector *StopPoint = BoxStopPoints.Find(BoxKey))
                {
                    Binding.StopLinePoints.AddUnique(*StopPoint);
                }
                if (ResizedTriggerBoxes.Contains(BoxKey))
                {
                    continue;
                }
                ResizedTriggerBoxes.Add(BoxKey);

                const FVector Extent = Box->GetUnscaledBoxExtent();
                if (Extent.X >= 450.0)
                {
                    continue;
                }
                FVector Fwd = Box->GetForwardVector();
                Fwd.Z = 0.0;
                if (!Fwd.Normalize())
                {
                    continue;
                }
                const FVector OrigLoc = Box->GetComponentLocation();
                double MaxUpstreamExtraCm = 550.0;
                for (int32 OtherIdx = 0; OtherIdx < Intersections.Num(); ++OtherIdx)
                {
                    if (OtherIdx == IntersectionIdx)
                    {
                        continue;
                    }
                    const FVector ToOther = Intersections[OtherIdx].Center - OrigLoc;
                    if (FMath::Abs(ToOther.Z) > 1200.0)
                    {
                        continue;
                    }
                    const double UpstreamCm = -FVector::DotProduct(FVector(ToOther.X, ToOther.Y, 0.0), Fwd);
                    const double LatCm = FMath::Abs(Fwd.X * ToOther.Y - Fwd.Y * ToOther.X);
                    if (UpstreamCm > 200.0 && UpstreamCm < 2200.0 && LatCm < 2000.0)
                    {
                        MaxUpstreamExtraCm = FMath::Min(MaxUpstreamExtraCm, FMath::Max(100.0, UpstreamCm - 1200.0));
                    }
                }
                const double DownstreamExtraCm = 250.0;
                const double NewHalfX = Extent.X + 0.5 * (MaxUpstreamExtraCm + DownstreamExtraCm);
                const double ShiftCm = 0.5 * (DownstreamExtraCm - MaxUpstreamExtraCm);
                Box->SetBoxExtent(FVector(NewHalfX, Extent.Y, Extent.Z), true);
                Box->SetWorldLocation(OrigLoc + Fwd * ShiftCm, false, nullptr, ETeleportType::TeleportPhysics);
            }

            if (ATrafficLightGroup *Group = PM.Comp->GetGroup())
            {
                ManagedGroups.Add(Group);
            }
            Bindings.Add(MoveTemp(Binding));
        }

        // Precompute crosswalk conflict records for Mode 2 (CARLA -> Mass) so
        // MassCrowd crosswalks and PedestrianGo flags stay synchronised with CARLA.
        if (bAnyBoundOnIntersection)
        {
            if (const FZoneGraphStorage *Storage = ZoneGraphSub->GetZoneGraphStorage(Matched.DataHandle))
            {
                FBoundIntersectionInfo Info;
                Info.Entity = Matched.Entity;
                for (const FMassLaneSample &LS : Matched.Lanes)
                {
                    Info.AllVehicleLanes.Add(LS.LanePtr);
                }

                TSet<int32> UniqueCrosswalks;
                for (const FMassTrafficPeriod &Period : Frag.Periods)
                {
                    for (int32 CWIdx : Period.CrosswalkLanes)
                    {
                        UniqueCrosswalks.Add(CWIdx);
                    }
                }

                for (int32 CWIdx : UniqueCrosswalks)
                {
                    FVector CWStart, CWDir, CWEnd, CWEndDir;
                    if (!GetZoneLaneStartEndAndDirs(*Storage, CWIdx, CWStart, CWDir, CWEnd, CWEndDir))
                    {
                        continue;
                    }
                    FCrosswalkRecord Rec;
                    Rec.CrosswalkLaneIndex = CWIdx;
                    UE::ZoneGraph::Query::GetLaneLength(*Storage, CWIdx, Rec.LengthCm);

                    TArray<FZoneGraphLinkedLane> Links;
                    UE::ZoneGraph::Query::GetLinkedLanes(
                        *Storage, CWIdx, EZoneLaneLinkType::Incoming,
                        EZoneLaneLinkFlags::All, EZoneLaneLinkFlags::None, Links);
                    for (const FZoneGraphLinkedLane &Link : Links)
                    {
                        if (Link.DestLane.IsValid())
                        {
                            Rec.WaitingLaneIndices.AddUnique(Link.DestLane.Index);
                        }
                    }

                    for (const FMassLaneSample &VL : Matched.Lanes)
                    {
                        if (FMath::Abs(VL.StartPos.Z - CWStart.Z) > 600.0)
                        {
                            continue;
                        }
                        // A green/yellow approach conflicts with its stop-line crosswalk
                        // (near StartPos, perpendicular to CWDir) and, for through-movements,
                        // with its far-side exit crosswalk (near EndPos).
                        const bool bStartsAtCrosswalk =
                            (PointToSegmentDistSq2D(VL.StartPos, CWStart, CWEnd) <= FMath::Square(700.0)) &&
                            (FMath::Abs(FVector::DotProduct(VL.Dir2D, CWDir)) < 0.78);
                        const bool bThroughExitsAtCrosswalk =
                            (FVector::DotProduct(VL.Dir2D, VL.EndDir2D) > 0.60) &&
                            (PointToSegmentDistSq2D(VL.EndPos, CWStart, CWEnd) <= FMath::Square(700.0)) &&
                            (FMath::Abs(FVector::DotProduct(VL.EndDir2D, CWDir)) < 0.78);
                        if (bStartsAtCrosswalk || bThroughExitsAtCrosswalk)
                        {
                            Rec.ConflictingVehicleLanes.AddUnique(VL.LanePtr);
                        }
                    }

                    Info.Crosswalks.Add(MoveTemp(Rec));
                }

                BoundIntersections.Add(MoveTemp(Info));
            }
        }
    }

    BoundCarlaLightCount = LiveCarlaLights;
    BoundMassIntersectionCount = LiveMassIntersections;

    int32 CrosswalkLanes = 0;
    for (const FBoundIntersectionInfo &Info : BoundIntersections)
    {
        CrosswalkLanes += Info.Crosswalks.Num();
    }
    UE_LOG(LogCarlaCitySample, Log,
           TEXT("CarlaTrafficLightSync: bound %d/%d CARLA traffic lights across %d Mass intersections "
                "(%d direct FMassTrafficLight, %d lane-state, %d unmatched, %d groups, %d crosswalk lanes)"),
           Bindings.Num(), LiveCarlaLights, Intersections.Num(),
           DirectLightMatches, LaneStateMatches, UnmatchedCarlaLights, ManagedGroups.Num(), CrosswalkLanes);

    if (UCarlaMassTrafficSafetySubsystem *Safety = World->GetSubsystem<UCarlaMassTrafficSafetySubsystem>())
    {
        Safety->ResetStopLines();
        int32 StopPoints = 0;
        for (const FSignalBinding &B : Bindings)
        {
            StopPoints += B.StopLinePoints.Num();
            for (const FZoneGraphTrafficLaneData *Lane : B.ControlledLanes)
            {
                Safety->AddIntersectionLaneStopPoints(Lane, B.StopLinePoints);
            }
        }
        UE_LOG(LogCarlaCitySample, Log,
               TEXT("CarlaTrafficLightSync: published %d CARLA stop line points for Mass stop alignment"),
               StopPoints);
    }
}

void UCarlaTrafficLightSyncProcessor::Execute(FMassEntityManager &EntityManager,
                                              FMassExecutionContext &Context)
{
    UWorld *World = GetWorld();
    if (World == nullptr)
    {
        return;
    }

    const int32 SyncMode = CVarCarlaSyncTrafficLights.GetValueOnGameThread();
    if (SyncMode <= 0)
    {
        if (bDuplicatesHidden)
        {
            ApplyDuplicatePoleVisibility(false);
        }
        if (bGroupsFrozenBySync)
        {
            SetManagedGroupsFrozen(false);
        }
        if (!OriginalControllerTimes.IsEmpty())
        {
            RestoreCrosswalkTiming();
            AppliedCrosswalkTimingKey = FVector3f(-1.0f);
        }
        return;
    }

    RebuildBindingsIfNeeded(World, EntityManager, Context);
    if (Bindings.IsEmpty())
    {
        return;
    }

    ApplyDuplicatePoleVisibility(
        CVarCarlaHideDuplicateTrafficLights.GetValueOnGameThread() != 0);

    UMassTrafficSubsystem *MassTrafficSub = World->GetSubsystem<UMassTrafficSubsystem>();
    const bool bMassVehiclesActive =
        (MassTrafficSub != nullptr && MassTrafficSub->HasTrafficVehicleAgents());

    // Mode 1 drives CARLA from MassTraffic when MassTraffic vehicles are running; if the user
    // despawned MassTraffic vehicles (`DisableMassTraffic 1`), UMassTrafficUpdateIntersectionsProcessor
    // stops ticking intersections, so Mode 1 automatically falls back to driving Epic's visual
    // overhead lights from CARLA's controllers.
    const bool bMassDrivesCarla = (SyncMode == 1 && bMassVehiclesActive);

    if (bMassDrivesCarla)
    {
        if (!OriginalControllerTimes.IsEmpty())
        {
            RestoreCrosswalkTiming();
            AppliedCrosswalkTimingKey = FVector3f(-1.0f);
        }
        SetManagedGroupsFrozen(true);
        const double Now = World->GetTimeSeconds();
        constexpr double kMinYellowSeconds = 2.5;

        // Copy Epic's live signal state onto every bound CARLA traffic light component,
        // guaranteeing a minimum Yellow clearance interval if a split-phase or preempted
        // Mass period ever transitions Green -> Red directly.
        for (FSignalBinding &B : Bindings)
        {
            UTrafficLightComponent *Comp = B.CarlaComponent.Get();
            if (!IsValid(Comp) || !EntityManager.IsEntityActive(B.IntersectionEntity))
            {
                continue;
            }
            const FMassTrafficIntersectionFragment &Frag =
                EntityManager.GetFragmentDataChecked<FMassTrafficIntersectionFragment>(B.IntersectionEntity);

            ETrafficLightState RawTarget = ETrafficLightState::Red;
            if (B.TrafficLightIndex != INDEX_NONE &&
                Frag.TrafficLights.IsValidIndex(B.TrafficLightIndex))
            {
                RawTarget = MassFlagsToCarlaState(
                    Frag.TrafficLights[B.TrafficLightIndex].TrafficLightStateFlags,
                    B.ControlledLanes);
            }
            else
            {
                RawTarget = MassLanesToCarlaState(B.ControlledLanes);
            }

            const ETrafficLightState CurrentState = Comp->GetLightState();
            ETrafficLightState TargetState = RawTarget;

            if (RawTarget == ETrafficLightState::Green)
            {
                B.HoldYellowUntilWorldTime = -1.0;
            }
            else if (RawTarget == ETrafficLightState::Yellow)
            {
                if (CurrentState != ETrafficLightState::Yellow)
                {
                    B.YellowStartedWorldTime = Now;
                }
            }
            else if (RawTarget == ETrafficLightState::Red)
            {
                if (CurrentState == ETrafficLightState::Green)
                {
                    // Never snap a live CARLA light directly from Green to Red with 0 s of Yellow.
                    B.YellowStartedWorldTime = Now;
                    B.HoldYellowUntilWorldTime = Now + kMinYellowSeconds;
                    TargetState = ETrafficLightState::Yellow;
                }
                else if (CurrentState == ETrafficLightState::Yellow)
                {
                    const double ElapsedYellow = Now - B.YellowStartedWorldTime;
                    if (B.HoldYellowUntilWorldTime > Now)
                    {
                        TargetState = ETrafficLightState::Yellow;
                    }
                    else if (ElapsedYellow >= 0.0 && ElapsedYellow < kMinYellowSeconds - 0.25)
                    {
                        B.HoldYellowUntilWorldTime = B.YellowStartedWorldTime + kMinYellowSeconds;
                        TargetState = ETrafficLightState::Yellow;
                    }
                }
            }

            if (CurrentState != TargetState)
            {
                Comp->SetLightState(TargetState);
            }
        }
    }
    else
    {
        // CARLA -> Mass mode (either explicit SyncTrafficLights == 2 or pure-CARLA fallback).
        SetManagedGroupsFrozen(false);
        if (CVarCarlaCrosswalkMinGreen.GetValueOnGameThread() != 0)
        {
            const FVector3f Key(float(BindingsGeneration),
                                CVarCarlaCrosswalkWalkSpeed.GetValueOnGameThread(),
                                CVarCarlaCrosswalkClearanceMargin.GetValueOnGameThread());
            if (Key != AppliedCrosswalkTimingKey)
            {
                AppliedCrosswalkTimingKey = Key;
                ApplyCrosswalkMinimumGreen();
            }
        }
        else if (!OriginalControllerTimes.IsEmpty())
        {
            RestoreCrosswalkTiming();
            AppliedCrosswalkTimingKey = FVector3f(-1.0f);
        }

        struct FLaneDesiredState
        {
            bool bGreen = false;
            bool bYellow = false;
        };

        TMap<FZoneGraphTrafficLaneData *, FLaneDesiredState> DesiredLanes;
        TMap<FMassEntityHandle, TPair<bool, bool>> IntersectionGreenYellow;
        // Seconds until each controlled lane's CARLA light turns green; < 0 when
        // the plan cannot be read this frame.
        TMap<FZoneGraphTrafficLaneData *, double> LaneSecondsUntilGreen;

        for (const FBoundIntersectionInfo &Info : BoundIntersections)
        {
            if (!EntityManager.IsEntityActive(Info.Entity))
            {
                continue;
            }
            IntersectionGreenYellow.Add(Info.Entity, TPair<bool, bool>(false, false));
            for (FZoneGraphTrafficLaneData *VL : Info.AllVehicleLanes)
            {
                if (VL != nullptr)
                {
                    DesiredLanes.Add(VL, FLaneDesiredState{});
                }
            }
            FMassTrafficIntersectionFragment &Frag =
                EntityManager.GetFragmentDataChecked<FMassTrafficIntersectionFragment>(Info.Entity);
            Frag.PeriodTimeRemaining = 3600.0f;
            for (FMassTrafficLight &ML : Frag.TrafficLights)
            {
                ML.TrafficLightStateFlags = EMassTrafficLightStateFlags::None;
            }
        }

        for (const FSignalBinding &B : Bindings)
        {
            const UTrafficLightComponent *Comp = B.CarlaComponent.Get();
            if (!IsValid(Comp) || !EntityManager.IsEntityActive(B.IntersectionEntity))
            {
                continue;
            }
            FMassTrafficIntersectionFragment &Frag =
                EntityManager.GetFragmentDataChecked<FMassTrafficIntersectionFragment>(B.IntersectionEntity);

            const ETrafficLightState CarlaState = Comp->GetLightState();
            const bool bIsGreen = (CarlaState == ETrafficLightState::Green);
            const bool bIsYellow = (CarlaState == ETrafficLightState::Yellow);

            if (TPair<bool, bool> *GY = IntersectionGreenYellow.Find(B.IntersectionEntity))
            {
                GY->Key |= bIsGreen;
                GY->Value |= bIsYellow;
            }

            if (B.TrafficLightIndex != INDEX_NONE &&
                Frag.TrafficLights.IsValidIndex(B.TrafficLightIndex))
            {
                FMassTrafficLight &MassLight = Frag.TrafficLights[B.TrafficLightIndex];
                if (bIsGreen)
                {
                    MassLight.TrafficLightStateFlags |= EMassTrafficLightStateFlags::VehicleGo;
                    MassLight.TrafficLightStateFlags &= ~EMassTrafficLightStateFlags::VehiclePrepareToStop;
                }
                else if (bIsYellow &&
                         (MassLight.TrafficLightStateFlags & EMassTrafficLightStateFlags::VehicleGo) ==
                             EMassTrafficLightStateFlags::None)
                {
                    MassLight.TrafficLightStateFlags |= EMassTrafficLightStateFlags::VehiclePrepareToStop;
                }
            }

            const double UntilGreen = SecondsUntilGreen(B.CarlaComponent.Get());
            for (FZoneGraphTrafficLaneData *Lane : B.ControlledLanes)
            {
                if (Lane != nullptr)
                {
                    FLaneDesiredState &State = DesiredLanes.FindOrAdd(Lane);
                    State.bGreen |= bIsGreen;
                    State.bYellow |= bIsYellow;
                    double &Until = LaneSecondsUntilGreen.FindOrAdd(Lane, TNumericLimits<double>::Max());
                    Until = (Until < 0.0 || UntilGreen < 0.0) ? -1.0 : FMath::Min(Until, UntilGreen);
                }
            }
        }

        if (bMassVehiclesActive)
        {
            for (const TPair<FZoneGraphTrafficLaneData *, FLaneDesiredState> &Pair : DesiredLanes)
            {
                FZoneGraphTrafficLaneData *Lane = Pair.Key;
                if (Lane == nullptr || !Lane->ConstData.bIsIntersectionLane)
                {
                    continue;
                }
                const bool bOpen = (Pair.Value.bGreen || Pair.Value.bYellow);
                const bool bClosing = (!Pair.Value.bGreen && Pair.Value.bYellow);
                Lane->bIsOpen = bOpen;
                Lane->bIsAboutToClose = bClosing;
                Lane->FractionUntilClosed = Pair.Value.bGreen ? 1.0f : (bClosing ? 0.5f : 0.0f);

                for (FZoneGraphTrafficLaneData *SplitLane : Lane->SplittingLanes)
                {
                    if (SplitLane != nullptr && SplitLane->ConstData.bIsIntersectionLane &&
                        !DesiredLanes.Contains(SplitLane))
                    {
                        SplitLane->bIsOpen = bOpen;
                        SplitLane->bIsAboutToClose = bClosing;
                    }
                }
            }
        }

        UMassCrowdSubsystem *CrowdSub = World->GetSubsystem<UMassCrowdSubsystem>();
        const float WalkSpeed = CVarCarlaCrosswalkWalkSpeed.GetValueOnGameThread();
        const float ClearanceMargin = FMath::Max(0.0f, CVarCarlaCrosswalkClearanceMargin.GetValueOnGameThread());
        for (FBoundIntersectionInfo &Info : BoundIntersections)
        {
            if (!EntityManager.IsEntityActive(Info.Entity))
            {
                continue;
            }
            FMassTrafficIntersectionFragment &Frag =
                EntityManager.GetFragmentDataChecked<FMassTrafficIntersectionFragment>(Info.Entity);

            const TPair<bool, bool> GY = IntersectionGreenYellow.FindRef(Info.Entity);
            const bool bAnyGreen = GY.Key;
            const bool bAnyYellow = GY.Value;

            TSet<int32> OpenedCrosswalkIndices;
            for (FCrosswalkRecord &Rec : Info.Crosswalks)
            {
                bool bConflictingVehicleOpen = false;
                double UntilConflictGreen = TNumericLimits<double>::Max();
                for (FZoneGraphTrafficLaneData *ConflictLane : Rec.ConflictingVehicleLanes)
                {
                    if (const FLaneDesiredState *State = DesiredLanes.Find(ConflictLane))
                    {
                        if (State->bGreen || State->bYellow)
                        {
                            bConflictingVehicleOpen = true;
                            break;
                        }
                    }
                    if (const double *Until = LaneSecondsUntilGreen.Find(ConflictLane))
                    {
                        UntilConflictGreen = (UntilConflictGreen < 0.0 || *Until < 0.0)
                                                 ? -1.0 : FMath::Min(UntilConflictGreen, *Until);
                    }
                }

                // A crosswalk opens only while its crossing approaches are red, and
                // lets pedestrians start only if those approaches stay red long enough
                // to walk across (issue #17). Pedestrians already on it keep walking;
                // MassTraffic vehicles yield to them (CarlaMassTrafficSafetyProcessor).
                bool bOpenCrosswalk;
                if (WalkSpeed <= 0.0f)
                {
                    bOpenCrosswalk = !bConflictingVehicleOpen && (bAnyGreen || !bAnyYellow);
                }
                else if (bConflictingVehicleOpen)
                {
                    bOpenCrosswalk = false;
                    Rec.bConflictWasOpen = true;
                }
                else if (UntilConflictGreen < 0.0)
                {
                    bOpenCrosswalk = Rec.bOpen; // plan unreadable for a frame: hold
                }
                else
                {
                    const double NeededSeconds = Rec.LengthCm / (100.0 * WalkSpeed) + ClearanceMargin;
                    bOpenCrosswalk = UntilConflictGreen >= NeededSeconds;
                    if (Rec.bConflictWasOpen && !bOpenCrosswalk && !Rec.bWarnedWindowTooShort)
                    {
                        static bool bWarnedAny = false;
                        if (!bWarnedAny)
                        {
                            UE_LOG(LogCarlaCitySample, Warning,
                                   TEXT("CarlaTrafficLightSync: some crosswalks get less red on their crossing "
                                        "approaches than walking across takes (length / "
                                        "carla.MassBridge.CrosswalkWalkSpeed + CrosswalkClearanceMargin), so "
                                        "pedestrians do not start there. Lengthen the CARLA light times, or set "
                                        "carla.MassBridge.CrosswalkWalkSpeed 0 for the v1.4.0 rule. Each such "
                                        "crosswalk is listed once below."));
                            bWarnedAny = true;
                        }
                        UE_LOG(LogCarlaCitySample, Log,
                               TEXT("CarlaTrafficLightSync: crosswalk lane %d (%.1f m) needs %.1f s of red, "
                                    "gets %.1f s"),
                               Rec.CrosswalkLaneIndex, Rec.LengthCm / 100.0f, NeededSeconds,
                               UntilConflictGreen);
                        Rec.bWarnedWindowTooShort = true;
                    }
                    Rec.bConflictWasOpen = false;
                }
                Rec.bOpen = bOpenCrosswalk;
                if (bOpenCrosswalk)
                {
                    OpenedCrosswalkIndices.Add(Rec.CrosswalkLaneIndex);
                }

                if (CrowdSub != nullptr && CrowdSub->HasCrowdDataForZoneGraph(Frag.ZoneGraphDataHandle))
                {
                    const ECrowdLaneState CrowdState =
                        bOpenCrosswalk ? ECrowdLaneState::Opened : ECrowdLaneState::Closed;
                    const FZoneGraphLaneHandle CWHandle(Rec.CrosswalkLaneIndex, Frag.ZoneGraphDataHandle);
                    if (CWHandle.IsValid())
                    {
                        CrowdSub->SetLaneState(CWHandle, CrowdState);
                    }
                    for (int32 WaitIdx : Rec.WaitingLaneIndices)
                    {
                        const FZoneGraphLaneHandle WaitHandle(WaitIdx, Frag.ZoneGraphDataHandle);
                        if (WaitHandle.IsValid())
                        {
                            CrowdSub->SetLaneState(WaitHandle, CrowdState);
                        }
                    }
                }
            }

            // Mirror open crosswalks onto Epic's visual PedestrianGo_* bits using the
            // authored period-to-light mapping inside Frag.Periods.
            if (OpenedCrosswalkIndices.Num() > 0)
            {
                const int32 NumMassLights = Frag.TrafficLights.Num();
                for (FMassTrafficPeriod &Period : Frag.Periods)
                {
                    if (Period.CrosswalkLanes.IsEmpty())
                    {
                        continue;
                    }
                    bool bAllPeriodCrosswalksOpen = true;
                    for (int32 CWIdx : Period.CrosswalkLanes)
                    {
                        if (!OpenedCrosswalkIndices.Contains(CWIdx))
                        {
                            bAllPeriodCrosswalksOpen = false;
                            break;
                        }
                    }
                    if (!bAllPeriodCrosswalksOpen)
                    {
                        continue;
                    }
                    for (int32 L = 0; L < NumMassLights; ++L)
                    {
                        if (const FMassTrafficLightControl *Ctrl =
                                Period.GetTrafficLightControl(static_cast<int8>(L)))
                        {
                            Frag.TrafficLights[L].TrafficLightStateFlags |=
                                (Ctrl->TrafficLightStateFlags & EMassTrafficLightStateFlags::PedestrianGo);
                        }
                    }
                }
            }
        }
    }
}
