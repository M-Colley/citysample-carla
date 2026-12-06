// Copyright (c) 2026 City Sample -> CARLA.
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#include "CarlaMassTrafficSafetySubsystem.h"

#include "CarlaCitySampleLog.h"

#include "Carla/Actor/ActorInfo.h"
#include "Carla/Actor/ActorRegistry.h"
#include "Carla/Actor/CarlaActor.h"
#include "Carla/Game/CarlaEpisode.h"
#include "Carla/Game/CarlaStatics.h"

#include "Engine/World.h"
#include "HAL/IConsoleManager.h"

#include "Mass/EntityFragments.h"
#include "MassActorSubsystem.h"
#include "MassCommonFragments.h"
#include "MassEntityManager.h"
#include "MassExecutionContext.h"
#include "MassRepresentationActorManagement.h"
#include "MassRepresentationFragments.h"
#include "MassRepresentationSubsystem.h"
#include "MassTraffic.h"
#include "MassTrafficFragments.h"

namespace
{
  static TAutoConsoleVariable<int32> CVarCarlaMassTrafficSafety(
      TEXT("carla.MassBridge.TrafficSafety"),
      1,
      TEXT("Enable spawn-zone clearance, cross-traffic conflict braking, lane-change "
           "cut-in guards, and stalled/damaged Mass vehicle recycling around CARLA vehicles.\n"
           "  0: off\n"
           "  1: on (default)"),
      ECVF_Default);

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
}

bool UCarlaMassTrafficSafetySubsystem::DoesSupportWorldType(const EWorldType::Type WorldType) const
{
    return WorldType == EWorldType::Game || WorldType == EWorldType::PIE;
}

void UCarlaMassTrafficSafetySubsystem::Deinitialize()
{
    CarlaVehicleFirstSeenTime.Reset();
    StalledSecondsByEntity.Reset();
    Super::Deinitialize();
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
    : TrafficVehicleQuery(*this), ParkedVehicleQuery(*this)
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

    ParkedVehicleQuery.AddTagRequirement<FMassTrafficParkedVehicleTag>(EMassFragmentPresence::All);
    ParkedVehicleQuery.AddRequirement<FTransformFragment>(EMassFragmentAccess::ReadOnly);
    ParkedVehicleQuery.AddRequirement<FMassActorFragment>(
        EMassFragmentAccess::ReadWrite, EMassFragmentPresence::Optional);
    ParkedVehicleQuery.AddRequirement<FMassRepresentationFragment>(
        EMassFragmentAccess::ReadWrite, EMassFragmentPresence::Optional);
    ParkedVehicleQuery.AddRequirement<FMassRepresentationLODFragment>(
        EMassFragmentAccess::ReadWrite, EMassFragmentPresence::Optional);
}

void UCarlaMassTrafficSafetyProcessor::Execute(FMassEntityManager &EntityManager,
                                               FMassExecutionContext &Context)
{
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
    TSet<uint32> LiveCarlaIds;
    bool bAnyNewlySpawned = false;

    for (const auto &Pair : Episode->GetActorRegistry())
    {
        const FCarlaActor *View = Pair.Value.Get();
        if (View == nullptr || View->IsDormant() ||
            View->GetActorType() != FCarlaActor::ActorType::Vehicle)
        {
            continue;
        }
        const AActor *Actor = View->GetActor();
        if (!IsValid(Actor))
        {
            continue;
        }

        const uint32 Id = View->GetActorId();
        LiveCarlaIds.Add(Id);
        const double FirstSeen = SafetySub->GetOrRecordVehicleSpawnTime(Id, Now);
        const bool bNewSpawn = (Now - FirstSeen) <= 2.5;
        bAnyNewlySpawned |= bNewSpawn;

        FVector Fwd = Actor->GetActorForwardVector();
        Fwd.Z = 0.0;
        if (!Fwd.Normalize())
        {
            Fwd = FVector::ForwardVector;
        }
        const FVector Right(-Fwd.Y, Fwd.X, 0.0);

        float HalfLen = 245.0f;
        float HalfWid = 105.0f;
        if (const FActorInfo *Info = View->GetActorInfo())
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

        const FVector Vel = Actor->GetVelocity();
        CarlaVehicles.Add(FActiveCarlaVehicle{
            Id,
            Actor->GetActorLocation(),
            Fwd,
            Right,
            Vel,
            static_cast<float>(Vel.Size2D()),
            HalfLen,
            HalfWid,
            bNewSpawn});
    }
    SafetySub->PruneCarlaVehicles(LiveCarlaIds);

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

    TrafficVehicleQuery.ForEachEntityChunk(Context,
        [&CarlaVehicles, &EntityManager, SafetySub, RepSub, Dt](FMassExecutionContext &ChunkCtx)
        {
            const int32 Num = ChunkCtx.GetNumEntities();
            const TConstArrayView<FTransformFragment> Transforms =
                ChunkCtx.GetFragmentView<FTransformFragment>();
            const TArrayView<FMassTrafficVehicleControlFragment> Controls =
                ChunkCtx.GetMutableFragmentView<FMassTrafficVehicleControlFragment>();
            const TArrayView<FMassTrafficObstacleAvoidanceFragment> Avoidances =
                ChunkCtx.GetMutableFragmentView<FMassTrafficObstacleAvoidanceFragment>();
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
            const bool bHasLaneChange =
                LaneChanges.Num() == Num && Lights.Num() == Num && NextVehicles.Num() == Num;
            const bool bHasDamage = Damages.Num() == Num;
            const bool bHasActor = Actors.Num() == Num && Reps.Num() == Num;
            const bool bHasRepLOD = RepLODs.Num() == Num;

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
                const FVector MRight(-MFwd.Y, MFwd.X, 0.0);

                FMassTrafficVehicleControlFragment &Ctrl = Controls[i];
                FMassTrafficObstacleAvoidanceFragment &Avoid = Avoidances[i];
                const float MassRadius = bHasRadius ? FMath::Max(160.0f, Radii[i].Radius) : 240.0f;
                const float MassSpeed = FMath::Max(0.0f, Ctrl.Speed);

                // 1. Recycle Mass vehicles damaged or stalled inside an open intersection for > 20 s.
                const bool bDamaged =
                    bHasDamage && Damages[i].VehicleDamageState != EMassTrafficVehicleDamageState::None;
                const bool bOpenNext = (Ctrl.NextLane == nullptr) || Ctrl.NextLane->bIsOpen;
                const bool bIntersectionStall =
                    Ctrl.CurrentLaneConstData.bIsIntersectionLane && bOpenNext && MassSpeed < 15.0f;
                const float StallSec =
                    SafetySub->AccumulateStallTime(Entity, Dt, bDamaged || bIntersectionStall);
                if ((bDamaged && StallSec >= 15.0f) || (bIntersectionStall && StallSec >= 22.0f))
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

                if (CarlaVehicles.IsEmpty())
                {
                    continue;
                }

                bool bRecycled = false;
                for (const FActiveCarlaVehicle &CV : CarlaVehicles)
                {
                    if (FMath::Abs(MPos.Z - CV.Pos.Z) > 450.0)
                    {
                        continue;
                    }
                    const double DistSq = FVector::DistSquared2D(MPos, CV.Pos);
                    if (DistSq > FMath::Square(5500.0))
                    {
                        continue;
                    }

                    const FVector RelFromCarla = MPos - CV.Pos;
                    const double AlongCarla =
                        RelFromCarla.X * CV.Fwd2D.X + RelFromCarla.Y * CV.Fwd2D.Y;
                    const double LatCarla =
                        RelFromCarla.X * CV.Right2D.X + RelFromCarla.Y * CV.Right2D.Y;

                    // 2. Spawn-zone protection: recycle Mass vehicles overlapping a newly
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
                            bRecycled = true;
                            break;
                        }
                    }

                    // 3. Cancel Mass lane changes cutting laterally into an active CARLA vehicle.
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

                    // 4. Swept trajectory conflict check (handles same-lane braking AND
                    //    unsignalised / wide-junction cross-traffic yielding).
                    const FVector ToCarlaNow = CV.Pos - MPos;
                    const double ForwardNow = ToCarlaNow.X * MFwd.X + ToCarlaNow.Y * MFwd.Y;
                    if (ForwardNow < -(CV.HalfLengthCm + MassRadius + 100.0))
                    {
                        // CARLA vehicle is already behind this Mass vehicle.
                        continue;
                    }

                    const float CombinedPadLat = CV.HalfWidthCm + 135.0f;
                    const float CombinedPadLong = CV.HalfLengthCm + MassRadius + 140.0f;

                    // Test 5 prediction samples over [0, 2.0 s] of the CARLA vehicle's motion
                    // against the Mass vehicle's forward path.
                    float EarliestConflictTime = TNumericLimits<float>::Max();
                    float ShortestClearGapCm = TNumericLimits<float>::Max();

                    for (int32 Step = 0; Step <= 4; ++Step)
                    {
                        const float TPred = 0.5f * static_cast<float>(Step);
                        if (Step > 0 && CV.SpeedCmS < 60.0f)
                        {
                            break;
                        }
                        const FVector CarlaPredPos = CV.Pos + CV.Vel * TPred;
                        const FVector Delta = CarlaPredPos - MPos;
                        const float ForwardDist =
                            static_cast<float>(Delta.X * MFwd.X + Delta.Y * MFwd.Y);
                        const float LateralDist =
                            static_cast<float>(FMath::Abs(Delta.X * MRight.X + Delta.Y * MRight.Y));

                        // Effective lateral corridor widens when headings cross at an angle.
                        const float HeadingCross =
                            static_cast<float>(FMath::Abs(MFwd.X * CV.Fwd2D.Y - MFwd.Y * CV.Fwd2D.X));
                        const float CorridorHalfWidth =
                            CombinedPadLat + HeadingCross * CV.HalfLengthCm;

                        if (ForwardDist > -120.0f && LateralDist <= CorridorHalfWidth)
                        {
                            const float ClearGap = FMath::Max(0.0f, ForwardDist - CombinedPadLong);
                            const float ReachTime =
                                (MassSpeed > 50.0f) ? (ClearGap / MassSpeed) : TPred;
                            // Conflict is relevant if the Mass car reaches the conflict zone
                            // before or shortly after the CARLA car occupies it.
                            if (Step == 0 || FMath::Abs(ReachTime - TPred) <= 1.6f || ClearGap < 900.0f)
                            {
                                ShortestClearGapCm = FMath::Min(ShortestClearGapCm, ClearGap);
                                EarliestConflictTime =
                                    FMath::Min(EarliestConflictTime, FMath::Max(0.05f, ReachTime));
                            }
                        }
                    }

                    if (ShortestClearGapCm < 4500.0f)
                    {
                        Avoid.DistanceToCollidingObstacle =
                            FMath::Min(Avoid.DistanceToCollidingObstacle, ShortestClearGapCm);
                        Avoid.TimeToCollidingObstacle =
                            FMath::Min(Avoid.TimeToCollidingObstacle, EarliestConflictTime);

                        if (ShortestClearGapCm < 2200.0f)
                        {
                            Avoid.DistanceToNext =
                                FMath::Min(Avoid.DistanceToNext, ShortestClearGapCm);
                        }
                        // Kinematic safety envelope so low-LOD Mass vehicles stop cleanly
                        // before contact even on acute unsignalised crossings.
                        const float SafeSpeedCap =
                            FMath::Max(0.0f, (ShortestClearGapCm - 220.0f) * 1.35f);
                        if (Ctrl.Speed > SafeSpeedCap)
                        {
                            Ctrl.Speed = SafeSpeedCap;
                        }
                    }
                }

                if (bRecycled)
                {
                    continue;
                }
            }
        });
}
