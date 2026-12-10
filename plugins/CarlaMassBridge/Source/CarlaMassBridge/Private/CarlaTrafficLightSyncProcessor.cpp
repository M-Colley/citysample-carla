// Copyright (c) 2026 City Sample -> CARLA.
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#include "CarlaTrafficLightSyncProcessor.h"

#include "CarlaCitySampleLog.h"
#include "CarlaMassBridgeSubsystem.h"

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
#include "MassExecutionContext.h"
#include "MassCrowdSubsystem.h"
#include "MassTraffic.h"
#include "MassTrafficFragments.h"
#include "MassTrafficSettings.h"
#include "MassTrafficSubsystem.h"
#include "MassTrafficUpdateIntersectionsProcessor.h"
#include "ZoneGraphQuery.h"
#include "ZoneGraphSubsystem.h"
#include "ZoneGraphTypes.h"

namespace
{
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
    if (SyncMode <= 0)
    {
        return;
    }
    if (SyncMode == 1 && CVarCarlaActuateSignalisedIntersections.GetValueOnGameThread() == 0)
    {
        return;
    }
    UMassTrafficSubsystem *MassTrafficSub = World->GetSubsystem<UMassTrafficSubsystem>();
    if (MassTrafficSub == nullptr || !MassTrafficSub->HasTrafficVehicleAgents())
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
    IntersectionQuery.ForEachEntityChunk(Context,
        [this](FMassExecutionContext &ChunkCtx)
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
        Bindings.Reset();
        BoundIntersections.Reset();
        ManagedGroups.Reset();
        ResizedTriggerBoxes.Reset();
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
        if (IsValid(*It))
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
        if (!IsValid(CarlaLight))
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
