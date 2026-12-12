// Copyright (c) 2026 City Sample -> CARLA.
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#include "CarlaMassRecycle.h"

#include "CarlaCitySampleLog.h"
#include "CarlaMassBridgeSubsystem.h"

#include "Engine/World.h"
#include "GameFramework/PlayerController.h"
#include "HAL/IConsoleManager.h"
#include "MassActorSpawnerSubsystem.h"
#include "MassActorSubsystem.h"
#include "MassCommonFragments.h"
#include "MassEntityManager.h"
#include "MassEntityQuery.h"
#include "MassEntitySubsystem.h"
#include "MassEntityView.h"
#include "MassExecutionContext.h"
#include "MassLODTypes.h"
#include "MassRepresentationActorManagement.h"
#include "MassRepresentationFragments.h"
#include "MassRepresentationSubsystem.h"
#include "MassRepresentationTypes.h"
#include "MassTrafficFragments.h"
#include "MassTrafficInterpolation.h"
#include "MassTrafficLaneChange.h"
#include "MassTrafficMovement.h"
#include "MassTrafficSettings.h"
#include "MassTrafficSubsystem.h"
#include "MassTrafficTypes.h"
#include "MassZoneGraphNavigationFragments.h"
#include "ZoneGraphSubsystem.h"

namespace
{
  UMassRepresentationSubsystem *ResolveRepSub(const FMassEntityView &View, UWorld *World)
  {
    if (const FMassRepresentationSubsystemSharedFragment *Shared =
            View.GetSharedFragmentDataPtr<FMassRepresentationSubsystemSharedFragment>())
    {
      if (Shared->RepresentationSubsystem != nullptr)
      {
        return Shared->RepresentationSubsystem;
      }
    }
    return World != nullptr ? World->GetSubsystem<UMassRepresentationSubsystem>() : nullptr;
  }

  // A relocated vehicle lands at least this far from where it was recycled. Vehicles on the
  // lanes before it can keep it as their NextVehicle until they change lanes; at this distance
  // they do not brake for it. The Overseer uses MinTransferDistance (500 m) for the same reason.
  constexpr float kMinTransferCm = 20000.0f;
  // It also lands at least this far from every observer, so it does not appear in front of the hero.
  constexpr float kMinObserverCm = 5000.0f;
  // It goes to a random one of this many free lanes farthest from the observers.
  constexpr int32 kPickAmong = 16;

  struct FFreeLane
  {
    FZoneGraphTrafficLaneData *Lane = nullptr;
    float ObserverDistance = 0.0f;
  };

  // UE::MassTraffic::FindNearbyVehiclesOnLane_RelativeToVehicleEntity
  // (MassTrafficLaneChange.cpp:214), which MassTraffic does not export: the vehicle ahead
  // when it is on the same lane, and the one whose NextVehicle is Entity, found by walking
  // the lane from its tail. False if the links of the lane are malformed.
  bool FindNeighboursOnLane(const FZoneGraphTrafficLaneData &Lane, FMassEntityHandle Entity,
      const FMassTrafficNextVehicleFragment &Next, const FMassEntityManager &EntityManager,
      FMassEntityHandle &OutBehind, FMassEntityHandle &OutAhead)
  {
    OutBehind.Reset();
    OutAhead.Reset();
    const FMassEntityHandle Ahead = Next.GetNextVehicle();
    if (Ahead.IsSet() && EntityManager.IsEntityActive(Ahead))
    {
      const FMassZoneGraphLaneLocationFragment *AheadLane =
          FMassEntityView(EntityManager, Ahead).GetFragmentDataPtr<FMassZoneGraphLaneLocationFragment>();
      if (AheadLane != nullptr && AheadLane->LaneHandle == Lane.LaneHandle)
      {
        OutAhead = Ahead;
      }
    }
    if (Lane.TailVehicle == Entity)
    {
      return true;
    }
    FMassEntityHandle March = Lane.TailVehicle;
    for (int32 Steps = 0; March.IsSet() && Steps < 1000; ++Steps)
    {
      if (!EntityManager.IsEntityActive(March))
      {
        return false;
      }
      const FMassEntityView View(EntityManager, March);
      const FMassZoneGraphLaneLocationFragment *MarchLane =
          View.GetFragmentDataPtr<FMassZoneGraphLaneLocationFragment>();
      const FMassTrafficNextVehicleFragment *MarchNext = View.GetFragmentDataPtr<FMassTrafficNextVehicleFragment>();
      if (MarchLane == nullptr || MarchNext == nullptr || MarchLane->LaneHandle != Lane.LaneHandle)
      {
        return false;
      }
      const FMassEntityHandle MarchNextVehicle = MarchNext->GetNextVehicle();
      if (MarchNextVehicle == Entity)
      {
        OutBehind = March;
        return true;
      }
      if (MarchNextVehicle == March)
      {
        return false;
      }
      March = MarchNextVehicle;
    }
    return false;
  }
}

void CarlaMassRecycle::PrepareTrafficVehicleForRecycle(FMassEntityHandle Entity,
    FMassTrafficVehicleControlFragment &Control, FMassActorFragment *Actor,
    FMassRepresentationFragment *Rep, FMassRepresentationLODFragment *RepLOD,
    UMassRepresentationSubsystem *RepSub)
{
    Control.Speed = 0.0f;

    // Same as UnsetVehicleCantStopAtLaneExit in MassTrafficVehicleControlProcessor.cpp,
    // with the uint8 counter kept from wrapping.
    if (Control.bCantStopAtLaneExit)
    {
        Control.bCantStopAtLaneExit = false;
        if (Control.NextLane != nullptr && Control.NextLane->NumReservedVehiclesOnLane > 0)
        {
            --Control.NextLane->NumReservedVehiclesOnLane;
        }
    }

    // The plain field writes come before the release: releasing can move the
    // entity to another archetype when it runs outside a processor, which
    // would leave these pointers dangling.
    if (Rep != nullptr)
    {
        Rep->CurrentRepresentation = EMassRepresentationType::None;
    }
    if (RepLOD != nullptr)
    {
        RepLOD->LOD = EMassLOD::Off;
    }
    if (Actor != nullptr && Rep != nullptr && RepSub != nullptr && Actor->IsValid())
    {
        UMassRepresentationActorManagement::ReleaseAnyActorOrCancelAnySpawning(
            *RepSub, Entity, *Actor, *Rep);
    }
}

bool CarlaMassRecycle::ReleaseVisualNow(FMassEntityManager &EntityManager,
    FMassEntityHandle Entity, UWorld *World)
{
    if (EntityManager.IsProcessing() || !EntityManager.IsEntityActive(Entity))
    {
        return false;
    }
    const FMassEntityView View(EntityManager, Entity);
    FMassActorFragment *Actor = View.GetFragmentDataPtr<FMassActorFragment>();
    FMassRepresentationFragment *Rep = View.GetFragmentDataPtr<FMassRepresentationFragment>();
    UMassRepresentationSubsystem *RepSub = ResolveRepSub(View, World);
    if (Actor == nullptr || Rep == nullptr || RepSub == nullptr)
    {
        return false;
    }
    const bool bHadActor = Actor->IsValid() || Rep->ActorSpawnRequestHandle.IsValid();
    UMassRepresentationActorManagement::ReleaseAnyActorOrCancelAnySpawning(
        *RepSub, Entity, *Actor, *Rep, nullptr, /*bImmediate=*/true);
    return bHadActor;
}

bool CarlaMassRecycle::RecycleTrafficVehicleNow(FMassEntityManager &EntityManager,
    FMassEntityHandle Entity, UWorld *World)
{
    if (EntityManager.IsProcessing() || !EntityManager.IsEntityActive(Entity))
    {
        return false;
    }

    // A trailer is not a lane follower: it has no control fragment and no
    // vehicle tag. Release its visual and recycle the tractor it is
    // constrained to; the trailer then follows the tractor.
    {
        const FMassEntityView TrailerView(EntityManager, Entity);
        if (TrailerView.HasTag<FMassTrafficVehicleTrailerTag>())
        {
            const FMassTrafficConstrainedVehicleFragment *Constraint =
                TrailerView.GetFragmentDataPtr<FMassTrafficConstrainedVehicleFragment>();
            const FMassEntityHandle Tractor =
                (Constraint != nullptr) ? Constraint->Vehicle : FMassEntityHandle();
            ReleaseVisualNow(EntityManager, Entity, World);
            return Tractor.IsSet() && Tractor != Entity &&
                   RecycleTrafficVehicleNow(EntityManager, Tractor, World);
        }
    }

    {
        const FMassEntityView Probe(EntityManager, Entity);
        if (!Probe.HasTag<FMassTrafficVehicleTag>() ||
            Probe.GetFragmentDataPtr<FMassTrafficVehicleControlFragment>() == nullptr)
        {
            return false;
        }
        // The tractor's trailer shares the road: release its visual as well.
        // This runs before the tractor's fragment pointers are taken.
        if (const FMassTrafficConstrainedTrailerFragment *Trailer =
                Probe.GetFragmentDataPtr<FMassTrafficConstrainedTrailerFragment>())
        {
            if (Trailer->Trailer.IsSet())
            {
                ReleaseVisualNow(EntityManager, Trailer->Trailer, World);
            }
        }
    }

    const FMassEntityView View(EntityManager, Entity);
    FMassTrafficVehicleControlFragment *Control =
        View.GetFragmentDataPtr<FMassTrafficVehicleControlFragment>();

    PrepareTrafficVehicleForRecycle(Entity, *Control,
        View.GetFragmentDataPtr<FMassActorFragment>(),
        View.GetFragmentDataPtr<FMassRepresentationFragment>(),
        View.GetFragmentDataPtr<FMassRepresentationLODFragment>(),
        ResolveRepSub(View, World));

    // The swap moves the entity to another archetype, so nothing touches the
    // fragment pointers after it.
    EntityManager.SwapTagsForEntity(Entity,
        FMassTrafficVehicleTag::StaticStruct(),
        FMassTrafficRecyclableVehicleTag::StaticStruct());
    return true;
}

CarlaMassRecycle::FRelocationSweep CarlaMassRecycle::RelocateRecyclableVehicles(
    FMassEntityManager &EntityManager, UWorld *World, TConstArrayView<FVector> Observers,
    const TSet<FMassEntityHandle> &Eligible, TSet<FMassEntityHandle> &OutRecyclable, int32 MaxMoves)
{
    FRelocationSweep Sweep;
    OutRecyclable.Reset();
    UMassTrafficSubsystem *TrafficSub = World != nullptr ? World->GetSubsystem<UMassTrafficSubsystem>() : nullptr;
    const UZoneGraphSubsystem *ZoneGraphSub = World != nullptr ? World->GetSubsystem<UZoneGraphSubsystem>() : nullptr;
    const UMassTrafficSettings *Settings = GetDefault<UMassTrafficSettings>();
    if (TrafficSub == nullptr || ZoneGraphSub == nullptr || Settings == nullptr || EntityManager.IsProcessing())
    {
        return Sweep;
    }

    TArray<FMassEntityHandle> Recyclable;
    {
        FMassEntityQuery Query(EntityManager.AsShared());
        Query.AddTagRequirement<FMassTrafficRecyclableVehicleTag>(EMassFragmentPresence::All);
        Query.AddRequirement<FMassTrafficVehicleControlFragment>(EMassFragmentAccess::ReadOnly);
        Query.AddRequirement<FMassTrafficVehicleDamageFragment>(EMassFragmentAccess::ReadOnly,
                                                               EMassFragmentPresence::Optional);
        FMassExecutionContext Ctx(EntityManager, 0.0f);
        Query.ForEachEntityChunk(Ctx, [&Recyclable, &Sweep](FMassExecutionContext &C)
        {
            const bool bHasDamage = !C.GetFragmentView<FMassTrafficVehicleDamageFragment>().IsEmpty();
            for (int32 i = 0; i < C.GetNumEntities(); ++i)
            {
                Recyclable.Add(C.GetEntity(i));
            }
            Sweep.OverseerVisible += bHasDamage ? C.GetNumEntities() : 0;
        });
    }
    Sweep.Recyclable = Recyclable.Num();
    if (Recyclable.IsEmpty())
    {
        return Sweep;
    }

    // The player view the Overseer measures from: the first local player controller (the CARLA spectator).
    FVector PlayerView = FVector::ZeroVector;
    bool bHasPlayerView = false;
    for (FConstPlayerControllerIterator It = World->GetPlayerControllerIterator(); It; ++It)
    {
        const APlayerController *PC = It->Get();
        if (PC != nullptr && PC->IsLocalController())
        {
            FRotator Unused;
            PC->GetPlayerViewPoint(PlayerView, Unused);
            bHasPlayerView = true;
            break;
        }
    }
    Sweep.OverseerLanes = bHasPlayerView ? 0 : -1;

    // Lanes a vehicle may be teleported onto, as in UMassTrafficOverseerProcessor::Execute
    // (MassTrafficOverseerProcessor.cpp:119-135, 189-205), and of those the empty ones that no
    // vehicle approaches.
    TArray<FFreeLane> FreeLanes;
    for (FMassTrafficZoneGraphData *Data : TrafficSub->GetMutableTrafficZoneGraphData())
    {
        if (Data == nullptr)
        {
            continue;
        }
        for (FZoneGraphTrafficLaneData &Lane : Data->TrafficLaneDataArray)
        {
            const bool bTeleportable = !Lane.ConstData.bIsIntersectionLane && Lane.bIsOpen &&
                                       Lane.MergingLanes.IsEmpty() && Lane.SplittingLanes.IsEmpty() &&
                                       Lane.NumVehiclesLaneChangingOntoLane == 0 &&
                                       Lane.NumVehiclesLaneChangingOffOfLane == 0 &&
                                       !UE::MassTraffic::AreVehiclesCurrentlyApproachingLaneFromIntersection(Lane);
            if (!bTeleportable)
            {
                continue;
            }
            const float LaneRadius = float(Lane.Radius);
            if (bHasPlayerView)
            {
                const float ToPlayer = FMath::Max(FVector::Distance(Lane.CenterLocation, PlayerView) - LaneRadius, 0.0f);
                Sweep.OverseerLanes += (Settings->LeastBusiestLaneDistanceToPlayerRange.Contains(ToPlayer) &&
                                        Lane.FunctionalDensity() <= Settings->LeastBusiestLaneMaxDensity)
                                           ? 1
                                           : 0;
            }
            if (Lane.TailVehicle.IsSet() || Lane.NumVehiclesOnLane > 0 || Lane.NumReservedVehiclesOnLane > 0 ||
                Lane.NumVehiclesApproachingLane > 0)
            {
                continue;
            }
            float ToObserver = Observers.IsEmpty() ? kMinObserverCm : TNumericLimits<float>::Max();
            for (const FVector &Observer : Observers)
            {
                ToObserver = FMath::Min(ToObserver,
                                        FMath::Max(FVector::Distance(Lane.CenterLocation, Observer) - LaneRadius, 0.0f));
            }
            FreeLanes.Add(FFreeLane{&Lane, ToObserver});
        }
    }
    Sweep.FreeLanes = FreeLanes.Num();
    FreeLanes.Sort([](const FFreeLane &A, const FFreeLane &B) { return A.ObserverDistance > B.ObserverDistance; });

    const float MinTransferCm = FMath::Min(Settings->MinTransferDistance, kMinTransferCm);
    TSet<const FZoneGraphTrafficLaneData *> UsedLanes;
    TArray<FMassEntityHandle> Moved;
    for (const FMassEntityHandle Entity : Recyclable)
    {
        if (Moved.Num() >= MaxMoves || !Eligible.Contains(Entity) || !EntityManager.IsEntityActive(Entity))
        {
            OutRecyclable.Add(Entity);
            continue;
        }
        const FMassEntityView View(EntityManager, Entity);
        const FAgentRadiusFragment *Radius = View.GetFragmentDataPtr<FAgentRadiusFragment>();
        const FMassTrafficRandomFractionFragment *Random = View.GetFragmentDataPtr<FMassTrafficRandomFractionFragment>();
        FMassTrafficNextVehicleFragment *Next = View.GetFragmentDataPtr<FMassTrafficNextVehicleFragment>();
        FMassTrafficVehicleLaneChangeFragment *LaneChange = View.GetFragmentDataPtr<FMassTrafficVehicleLaneChangeFragment>();
        FMassTrafficVehicleControlFragment *Control = View.GetFragmentDataPtr<FMassTrafficVehicleControlFragment>();
        FMassTrafficVehicleLightsFragment *Lights = View.GetFragmentDataPtr<FMassTrafficVehicleLightsFragment>();
        FMassTrafficInterpolationFragment *Interp = View.GetFragmentDataPtr<FMassTrafficInterpolationFragment>();
        FTransformFragment *Transform = View.GetFragmentDataPtr<FTransformFragment>();
        // Optional: the City Sample traffic vehicles have no damage fragment.
        FMassTrafficVehicleDamageFragment *Damage = View.GetFragmentDataPtr<FMassTrafficVehicleDamageFragment>();
        FMassZoneGraphLaneLocationFragment *LaneLocation = View.GetFragmentDataPtr<FMassZoneGraphLaneLocationFragment>();
        const FMassTrafficLaneOffsetFragment *LaneOffset = View.GetFragmentDataPtr<FMassTrafficLaneOffsetFragment>();
        FMassTrafficObstacleAvoidanceFragment *Avoid = View.GetFragmentDataPtr<FMassTrafficObstacleAvoidanceFragment>();
        FMassRepresentationFragment *Rep = View.GetFragmentDataPtr<FMassRepresentationFragment>();
        FZoneGraphTrafficLaneData *CurrentLane =
            LaneLocation != nullptr ? TrafficSub->GetMutableTrafficLaneData(LaneLocation->LaneHandle) : nullptr;
        if (Radius == nullptr || Random == nullptr || Next == nullptr || LaneChange == nullptr || Control == nullptr ||
            Lights == nullptr || Interp == nullptr || Transform == nullptr || LaneOffset == nullptr ||
            Avoid == nullptr || Rep == nullptr || CurrentLane == nullptr)
        {
            ++Sweep.Unlinked;
            OutRecyclable.Add(Entity);
            continue;
        }

        // A random one of the kPickAmong free lanes farthest from the observers.
        const FVector Position = Transform->GetTransform().GetLocation();
        TArray<FZoneGraphTrafficLaneData *, TInlineAllocator<kPickAmong>> Picks;
        for (const FFreeLane &Free : FreeLanes)
        {
            if (Picks.Num() >= kPickAmong || Free.ObserverDistance < kMinObserverCm)
            {
                break;
            }
            if (Free.Lane == CurrentLane || UsedLanes.Contains(Free.Lane) || Free.Lane->Length < 4.0f * Radius->Radius ||
                (Control->bRestrictedToTrunkLanesOnly && !Free.Lane->ConstData.bIsTrunkLane) ||
                FVector::Distance(Free.Lane->CenterLocation, Position) < MinTransferCm)
            {
                continue;
            }
            Picks.Add(Free.Lane);
        }
        if (Picks.IsEmpty())
        {
            ++Sweep.NoLane;
            OutRecyclable.Add(Entity);
            continue;
        }
        FZoneGraphTrafficLaneData &Target = *Picks[FMath::RandHelper(Picks.Num())];

        // As the Overseer: no lane change in progress (MassTrafficOverseerProcessor.cpp:289-293), and
        // no reservation, which TeleportVehicleToAnotherLane refuses (MassTrafficMovement.cpp:571-576).
        if (Control->bCantStopAtLaneExit)
        {
            Control->bCantStopAtLaneExit = false;
            if (Control->NextLane != nullptr && Control->NextLane->NumReservedVehiclesOnLane > 0)
            {
                --Control->NextLane->NumReservedVehiclesOnLane;
            }
        }
        if (LaneChange->IsLaneChangeInProgress())
        {
            LaneChange->EndLaneChangeProgression(*Lights, *Next, EntityManager);
        }
        FMassEntityHandle Behind, Ahead;
        const FMassEntityHandle OldTail = CurrentLane->TailVehicle;
        const FZoneGraphLaneHandle FromLane = CurrentLane->LaneHandle;
        const bool bLinked = FindNeighboursOnLane(*CurrentLane, Entity, *Next, EntityManager, Behind, Ahead);
        bool bCountRaised = false;
        if (!bLinked)
        {
            // TeleportVehicleToAnotherLane refuses a vehicle that the lane's links do not reach.
            // No vehicle they reach leads to it: as the lane's tail with OldTail ahead, the
            // teleport unlinks it by handing the tail back to OldTail.
            CurrentLane->TailVehicle = Entity;
            Behind.Reset();
            Ahead = OldTail;
            // The teleport decrements NumVehiclesOnLane, a uint8 that may no longer count the vehicle.
            if (CurrentLane->NumVehiclesOnLane == 0)
            {
                ++CurrentLane->NumVehiclesOnLane;
                bCountRaised = true;
            }
        }
        FMassTrafficNextVehicleFragment *BehindNext =
            Behind.IsSet() ? FMassEntityView(EntityManager, Behind).GetFragmentDataPtr<FMassTrafficNextVehicleFragment>()
                           : nullptr;
        const float Distance = FMath::FRandRange(0.5f * Target.Length, Target.Length - Radius->Radius);
        const bool bTeleported = (!Behind.IsSet() || BehindNext != nullptr) &&
                                 UE::MassTraffic::TeleportVehicleToAnotherLane(Entity, *CurrentLane, *Control, *Radius,
                                     *Random, *LaneLocation, *Next, *Avoid, Target, Distance, Behind, BehindNext, Ahead,
                                     FMassEntityHandle(), nullptr, nullptr, nullptr, nullptr, FMassEntityHandle(),
                                     nullptr, nullptr, *Settings, EntityManager);
        if (!bTeleported)
        {
            // The teleport checks everything before it changes a link.
            if (!bLinked)
            {
                CurrentLane->TailVehicle = OldTail;
                if (bCountRaised)
                {
                    --CurrentLane->NumVehiclesOnLane;
                }
            }
            ++Sweep.Unlinked;
            OutRecyclable.Add(Entity);
            continue;
        }
        if (!bLinked)
        {
            ++Sweep.Relinked;
            UE_LOG(LogCarlaCitySample, Log,
                   TEXT("Recycled MassTraffic vehicle %d was missing from the next-vehicle links of lane %s; "
                        "relocated it to lane %s"),
                   Entity.Index, *FromLane.ToString(), *Target.LaneHandle.ToString());
        }
        UsedLanes.Add(&Target);

        // As MoveVehicleToFreeSpaceOnRandomLane (MassTrafficOverseerProcessor.cpp:690-705).
        if (const FZoneGraphStorage *Storage = ZoneGraphSub->GetZoneGraphStorage(Target.LaneHandle.DataHandle))
        {
            FTransform NewTransform;
            UE::MassTraffic::InterpolatePositionAndOrientationAlongLane(*Storage, Target.LaneHandle.Index, Distance,
                ETrafficVehicleMovementInterpolationMethod::CubicBezier, Interp->LaneLocationLaneSegment, NewTransform);
            NewTransform.AddToTranslation(NewTransform.GetRotation().GetRightVector() * LaneOffset->LateralOffset);
            Rep->PrevTransform = NewTransform;
            Transform->SetTransform(NewTransform);
        }
        if (Damage != nullptr)
        {
            Damage->VehicleDamageState = EMassTrafficVehicleDamageState::None;
        }
        Control->Speed = 0.0f;
        Moved.Add(Entity);
    }

    // The swaps move entities to another archetype, so they come after every fragment pointer use.
    for (const FMassEntityHandle Entity : Moved)
    {
        EntityManager.SwapTagsForEntity(Entity, FMassTrafficRecyclableVehicleTag::StaticStruct(),
                                        FMassTrafficVehicleTag::StaticStruct());
    }
    Sweep.Relocated = Moved.Num();
    return Sweep;
}

namespace
{
  // Creates the state RelocateRecyclableVehicles repairs: recycles the first traffic vehicle found
  // at least the given distance from the observer and removes it from its lane's next-vehicle links,
  // as TeleportVehicleToAnotherLane would, without changing its lane location.
  void DropRecycledVehicleFromLaneLinks(const TArray<FString> &Args, UWorld *World)
  {
    UMassEntitySubsystem *EntitySub = World != nullptr ? World->GetSubsystem<UMassEntitySubsystem>() : nullptr;
    UMassTrafficSubsystem *TrafficSub = World != nullptr ? World->GetSubsystem<UMassTrafficSubsystem>() : nullptr;
    if (EntitySub == nullptr || TrafficSub == nullptr || EntitySub->GetMutableEntityManager().IsProcessing())
    {
      return;
    }
    FMassEntityManager &EntityManager = EntitySub->GetMutableEntityManager();
    const UCarlaMassBridgeSubsystem *Bridge = World->GetSubsystem<UCarlaMassBridgeSubsystem>();
    const FVector Observer = Bridge != nullptr ? Bridge->GetObserverLocation() : FVector::ZeroVector;
    const double MinCm = 100.0 * (Args.Num() > 0 ? FCString::Atod(*Args[0]) : 300.0);

    FMassEntityHandle Pick;
    double PickCm = 0.0;
    FMassEntityQuery Query(EntityManager.AsShared());
    Query.AddTagRequirement<FMassTrafficVehicleTag>(EMassFragmentPresence::All);
    Query.AddRequirement<FTransformFragment>(EMassFragmentAccess::ReadOnly);
    Query.AddRequirement<FMassTrafficVehicleControlFragment>(EMassFragmentAccess::ReadOnly);
    Query.AddRequirement<FMassTrafficVehicleLaneChangeFragment>(EMassFragmentAccess::ReadOnly);
    FMassExecutionContext Ctx(EntityManager, 0.0f);
    Query.ForEachEntityChunk(Ctx, [&](FMassExecutionContext &C)
    {
      const TConstArrayView<FTransformFragment> Transforms = C.GetFragmentView<FTransformFragment>();
      const TConstArrayView<FMassTrafficVehicleControlFragment> Controls =
          C.GetFragmentView<FMassTrafficVehicleControlFragment>();
      const TConstArrayView<FMassTrafficVehicleLaneChangeFragment> LaneChanges =
          C.GetFragmentView<FMassTrafficVehicleLaneChangeFragment>();
      for (int32 i = 0; i < C.GetNumEntities() && !Pick.IsSet(); ++i)
      {
        const double Cm = FVector::Distance(Transforms[i].GetTransform().GetLocation(), Observer);
        if (Cm >= MinCm && !Controls[i].bCantStopAtLaneExit && !LaneChanges[i].IsLaneChangeInProgress())
        {
          Pick = C.GetEntity(i);
          PickCm = Cm;
        }
      }
    });
    if (!Pick.IsSet())
    {
      UE_LOG(LogCarlaCitySample, Warning, TEXT("TestDropFromLaneLinks: no traffic vehicle %.0f m from the observer"),
             MinCm / 100.0);
      return;
    }

    FMassEntityHandle Behind, Ahead, PickNext;
    FZoneGraphTrafficLaneData *Lane = nullptr;
    {
      const FMassEntityView View(EntityManager, Pick);
      const FMassZoneGraphLaneLocationFragment *Location = View.GetFragmentDataPtr<FMassZoneGraphLaneLocationFragment>();
      const FMassTrafficNextVehicleFragment *Next = View.GetFragmentDataPtr<FMassTrafficNextVehicleFragment>();
      Lane = Location != nullptr ? TrafficSub->GetMutableTrafficLaneData(Location->LaneHandle) : nullptr;
      if (Lane == nullptr || Next == nullptr || !FindNeighboursOnLane(*Lane, Pick, *Next, EntityManager, Behind, Ahead))
      {
        UE_LOG(LogCarlaCitySample, Warning, TEXT("TestDropFromLaneLinks: vehicle %d is not linked into its lane"),
               Pick.Index);
        return;
      }
      PickNext = Next->GetNextVehicle();
    }
    if (!CarlaMassRecycle::RecycleTrafficVehicleNow(EntityManager, Pick, World))
    {
      return;
    }
    if (!Behind.IsSet())
    {
      Lane->TailVehicle = Ahead;
    }
    else if (FMassTrafficNextVehicleFragment *BehindNext =
                 FMassEntityView(EntityManager, Behind).GetFragmentDataPtr<FMassTrafficNextVehicleFragment>())
    {
      // The vehicle behind follows what the dropped one followed, also on the next lane.
      if (PickNext.IsSet() && PickNext != Behind)
      {
        BehindNext->SetNextVehicle(Behind, PickNext);
      }
      else
      {
        BehindNext->UnsetNextVehicle();
      }
    }
    UE_LOG(LogCarlaCitySample, Log,
           TEXT("TestDropFromLaneLinks: recycled vehicle %d on lane %s, %.0f m from the observer, and removed it "
                "from the lane's next-vehicle links"),
           Pick.Index, *Lane->LaneHandle.ToString(), PickCm / 100.0);
  }

  FAutoConsoleCommandWithWorldAndArgs CmdTestDropFromLaneLinks(
      TEXT("carla.MassBridge.TestDropFromLaneLinks"),
      TEXT("Test of the recycled-vehicle relocation: recycles one MassTraffic vehicle at least the given distance "
           "from the observer (metres, default 300) and removes it from its lane's next-vehicle links. The "
           "relocation sweep should move it within 2 s and log it."),
      FConsoleCommandWithWorldAndArgsDelegate::CreateStatic(&DropRecycledVehicleFromLaneLinks));
}
