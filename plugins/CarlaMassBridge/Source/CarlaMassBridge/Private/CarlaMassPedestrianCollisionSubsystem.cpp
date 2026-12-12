// Copyright (c) 2026 City Sample -> CARLA.
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#include "CarlaMassPedestrianCollisionSubsystem.h"

#include "CarlaCitySampleLog.h"
#include "CarlaMassBridgeProcessor.h"

#include "Carla/Actor/ActorData.h"
#include "Carla/Actor/ActorDescription.h"
#include "Carla/Actor/ActorInfo.h"
#include "Carla/Actor/ActorRegistry.h"
#include "Carla/Actor/CarlaActor.h"
#include "Carla/Game/CarlaEpisode.h"
#include "Carla/Game/CarlaStatics.h"
#include "Carla/Sensor/CollisionSensor.h"
#include "Carla/Util/BoundingBox.h"
#include "Carla/Util/BoundingBoxCalculator.h"

#include "Components/SceneComponent.h"
#include "Engine/HitResult.h"
#include "Engine/World.h"
#include "EngineUtils.h"
#include "HAL/IConsoleManager.h"

#include "Mass/EntityFragments.h"
#include "MassCommonFragments.h"
#include "MassCrowdFragments.h"
#include "MassEntityManager.h"
#include "MassExecutionContext.h"
#include "MassMovementFragments.h"

namespace
{
  namespace crp = carla::rpc;

  static TAutoConsoleVariable<int32> CVarCarlaPedestrianCollision(
      TEXT("carla.MassBridge.PedestrianCollision"),
      1,
      TEXT("Detect collisions between CARLA vehicles carrying sensor.other.collision "
           "and City Sample's ECS MassCrowd pedestrians.\n"
           "  0: off\n"
           "  1: on (default)"),
      ECVF_Default);

  constexpr double kContactCooldownSeconds = 0.35;
  constexpr double kStandInExpireSeconds = 2.5;
  constexpr float kPedHalfHeightCm = 90.0f;
  constexpr float kAssumedPedestrianMassKg = 75.0f;
}

bool UCarlaMassPedestrianCollisionSubsystem::DoesSupportWorldType(
    const EWorldType::Type WorldType) const
{
    return WorldType == EWorldType::Game || WorldType == EWorldType::PIE;
}

void UCarlaMassPedestrianCollisionSubsystem::Deinitialize()
{
    UWorld *World = GetWorld();
    UCarlaEpisode *Episode = World ? UCarlaStatics::GetCurrentEpisode(World) : nullptr;
    for (const TPair<FMassEntityHandle, FStandInEntry> &Pair : ActiveStandIns)
    {
        ReleaseStandIn(Pair.Value, Episode);
    }
    ActiveStandIns.Reset();
    RecentContacts.Reset();
    PrevVehicleTransforms.Reset();
    Super::Deinitialize();
}

bool UCarlaMassPedestrianCollisionSubsystem::GetAndUpdatePrevTransform(
    AActor *Vehicle,
    const FTransform &CurrentTransform,
    FTransform &OutPrevTransform)
{
    const FObjectKey Key(Vehicle);
    if (const FTransform *Prev = PrevVehicleTransforms.Find(Key))
    {
        OutPrevTransform = *Prev;
        PrevVehicleTransforms.Add(Key, CurrentTransform);
        return true;
    }
    OutPrevTransform = CurrentTransform;
    PrevVehicleTransforms.Add(Key, CurrentTransform);
    return false;
}

bool UCarlaMassPedestrianCollisionSubsystem::ShouldEmitContact(
    AActor *Vehicle,
    FMassEntityHandle CrowdEntity,
    double NowSeconds)
{
    const TPair<FObjectKey, FMassEntityHandle> Key(FObjectKey(Vehicle), CrowdEntity);
    if (const double *LastTime = RecentContacts.Find(Key))
    {
        if (NowSeconds - *LastTime < kContactCooldownSeconds)
        {
            return false;
        }
    }
    RecentContacts.Add(Key, NowSeconds);
    return true;
}

AActor *UCarlaMassPedestrianCollisionSubsystem::AcquireStandInForCrowdEntity(
    FMassEntityHandle CrowdEntity,
    const FTransform &PedTransform,
    const FVector &PedVelocity,
    float PedRadiusCm,
    double NowSeconds)
{
    UWorld *World = GetWorld();
    UCarlaEpisode *Episode = World ? UCarlaStatics::GetCurrentEpisode(World) : nullptr;
    if (World == nullptr || Episode == nullptr)
    {
        return nullptr;
    }

    FActorRegistry &Registry = Episode->GetActorRegistry();
    const FVector PedLoc = PedTransform.GetLocation();

    if (FStandInEntry *Existing = ActiveStandIns.Find(CrowdEntity))
    {
        AActor *StandIn = Existing->StandInActor.Get();
        FCarlaActor *View = Registry.FindCarlaActor(Existing->DormantActorId);
        if (IsValid(StandIn) && View != nullptr)
        {
            Existing->LastHitTime = NowSeconds;
            StandIn->SetActorTransform(PedTransform);
            if (FActorData *Data = View->GetActorData())
            {
                Data->Location = FDVector(PedLoc);
                Data->Rotation = PedTransform.GetRotation();
                Data->Scale = PedTransform.GetScale3D();
                Data->Velocity = PedVelocity;
            }
            return StandIn;
        }
        ReleaseStandIn(*Existing, Episode);
        ActiveStandIns.Remove(CrowdEntity);
    }

    // Reuse an existing CarlaMassBridge dormant walker proxy if one already mirrors this pedestrian.
    uint32 TargetDormantId = 0;
    bool bOwnedDormant = false;
    double BestDistSq = FMath::Square(90.0);
    for (const auto &Pair : Registry)
    {
        const FCarlaActor *View = Pair.Value.Get();
        if (View == nullptr || !View->IsDormant() ||
            View->GetActorType() != FCarlaActor::ActorType::Walker ||
            View->GetActor() != nullptr)
        {
            continue;
        }
        if (const FActorData *Data = View->GetActorData())
        {
            const double D2 = FVector::DistSquared(Data->Location.ToFVector(), PedLoc);
            if (D2 < BestDistSq)
            {
                BestDistSq = D2;
                TargetDormantId = View->GetActorId();
            }
        }
    }

    FActorDescription Desc;
    Desc.Id = TEXT("walker.mass.citysample");
    Desc.UId = 0u;

    if (TargetDormantId == 0)
    {
        TSet<crp::CityObjectLabel> Tags;
        Tags.Add(crp::CityObjectLabel::Pedestrians);
        const FBoundingBox Box{
            FVector(0.0f, 0.0f, kPedHalfHeightCm),
            FVector(PedRadiusCm, PedRadiusCm, kPedHalfHeightCm),
            FRotator::ZeroRotator};

        if (FCarlaActor *Created = Registry.RegisterDormant(
                Desc, FCarlaActor::ActorType::Walker, Tags, Box, World))
        {
            TargetDormantId = Created->GetActorId();
            bOwnedDormant = true;
            if (FActorData *Data = Created->GetActorData())
            {
                Data->Location = FDVector(PedLoc);
                Data->Rotation = PedTransform.GetRotation();
                Data->Scale = PedTransform.GetScale3D();
                Data->Velocity = PedVelocity;
            }
        }
    }

    if (TargetDormantId == 0)
    {
        return nullptr;
    }

    FActorSpawnParameters SpawnParams;
    SpawnParams.SpawnCollisionHandlingOverride =
        ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
    AActor *StandIn = World->SpawnActor<AActor>(AActor::StaticClass(), PedTransform, SpawnParams);
    if (!IsValid(StandIn))
    {
        if (bOwnedDormant)
        {
            Registry.Deregister(TargetDormantId);
        }
        return nullptr;
    }

    USceneComponent *Root = NewObject<USceneComponent>(StandIn, TEXT("PedCollisionRoot"));
    StandIn->SetRootComponent(Root);
    Root->SetWorldTransform(PedTransform);
    Root->RegisterComponent();
    StandIn->SetActorHiddenInGame(true);
    StandIn->SetActorEnableCollision(false);
    StandIn->Tags.Add(FName(TEXT("Pedestrians")));

    Registry.Register(*StandIn, Desc, TargetDormantId);
    ActiveStandIns.Add(
        CrowdEntity,
        FStandInEntry{StandIn, TargetDormantId, bOwnedDormant, NowSeconds});
    return StandIn;
}

void UCarlaMassPedestrianCollisionSubsystem::CleanupExpiredStandIns(double NowSeconds)
{
    UWorld *World = GetWorld();
    UCarlaEpisode *Episode = World ? UCarlaStatics::GetCurrentEpisode(World) : nullptr;

    for (auto It = RecentContacts.CreateIterator(); It; ++It)
    {
        if (NowSeconds - It.Value() > kStandInExpireSeconds)
        {
            It.RemoveCurrent();
        }
    }

    for (auto It = ActiveStandIns.CreateIterator(); It; ++It)
    {
        FStandInEntry &Entry = It.Value();
        if (NowSeconds - Entry.LastHitTime < kStandInExpireSeconds)
        {
            continue;
        }
        ReleaseStandIn(Entry, Episode);
        It.RemoveCurrent();
    }
}

void UCarlaMassPedestrianCollisionSubsystem::ReleaseStandIn(const FStandInEntry &Entry,
                                                           UCarlaEpisode *Episode)
{
    AActor *StandIn = Entry.StandInActor.Get();
    if (Episode != nullptr && Entry.DormantActorId != 0)
    {
        FActorRegistry &Registry = Episode->GetActorRegistry();
        if (Entry.bOwnedDormantRegistration)
        {
            Registry.Deregister(Entry.DormantActorId);
        }
        else if (const FCarlaActor *View = Registry.FindCarlaActor(Entry.DormantActorId);
                 View != nullptr && View->IsDormant())
        {
            // A reused walker proxy of the bridge: it stays registered and dormant,
            // and the next contact with this pedestrian reuses it again. Only this
            // subsystem binds an actor to a dormant walker entry, and UnbindActor()
            // also clears a stand-in that is already pending kill.
            Registry.UnbindActor(Entry.DormantActorId);
        }
    }
    if (StandIn != nullptr && IsValid(StandIn) &&
        (Episode == nullptr || Episode->FindCarlaActor(StandIn) == nullptr))
    {
        StandIn->Destroy();
    }
}

UCarlaMassPedestrianCollisionProcessor::UCarlaMassPedestrianCollisionProcessor()
    : CrowdQuery(*this)
{
    ExecutionFlags = static_cast<int32>(EProcessorExecutionFlags::All);
    ProcessingPhase = EMassProcessingPhase::PostPhysics;
    bRequiresGameThreadExecution = true;
    ExecutionOrder.ExecuteAfter.Add(UCarlaMassBridgeProcessor::StaticClass()->GetFName());
}

void UCarlaMassPedestrianCollisionProcessor::ConfigureQueries(
    const TSharedRef<FMassEntityManager> &EntityManager)
{
    CrowdQuery.AddTagRequirement<FMassCrowdTag>(EMassFragmentPresence::All);
    CrowdQuery.AddRequirement<FTransformFragment>(EMassFragmentAccess::ReadOnly);
    CrowdQuery.AddRequirement<FMassVelocityFragment>(
        EMassFragmentAccess::ReadOnly, EMassFragmentPresence::Optional);
    CrowdQuery.AddRequirement<FAgentRadiusFragment>(
        EMassFragmentAccess::ReadOnly, EMassFragmentPresence::Optional);
}

void UCarlaMassPedestrianCollisionProcessor::Execute(FMassEntityManager &EntityManager,
                                                     FMassExecutionContext &Context)
{
    if (CVarCarlaPedestrianCollision.GetValueOnGameThread() == 0)
    {
        return;
    }

    UWorld *World = GetWorld();
    if (World == nullptr)
    {
        return;
    }
    UCarlaMassPedestrianCollisionSubsystem *Sub =
        World->GetSubsystem<UCarlaMassPedestrianCollisionSubsystem>();
    const UCarlaEpisode *Episode = UCarlaStatics::GetCurrentEpisode(World);
    if (Sub == nullptr || Episode == nullptr)
    {
        return;
    }

    const double Now = World->GetTimeSeconds();

    struct FMonitoredVehicle
    {
        AActor *Owner = nullptr;
        FTransform PrevTf;
        FTransform CurrTf;
        FVector LocalBoxOrigin = FVector(0.0f, 0.0f, 75.0f);
        FVector BoxExtent = FVector(240.0f, 100.0f, 75.0f);
        FVector Velocity = FVector::ZeroVector;
        FVector BroadphaseMid = FVector::ZeroVector;
        double BroadphaseRadiusSq = 0.0;
        int32 Substeps = 1;
    };

    TArray<FMonitoredVehicle> Monitored;
    TSet<AActor *> SeenOwners;
    for (TActorIterator<ACollisionSensor> SensorIt(World); SensorIt; ++SensorIt)
    {
        ACollisionSensor *Sensor = *SensorIt;
        if (!IsValid(Sensor))
        {
            continue;
        }
        AActor *Owner = Sensor->GetOwner();
        if (!IsValid(Owner) || SeenOwners.Contains(Owner))
        {
            continue;
        }
        SeenOwners.Add(Owner);

        FMonitoredVehicle Entry;
        Entry.Owner = Owner;
        Entry.CurrTf = Owner->GetActorTransform();
        Sub->GetAndUpdatePrevTransform(Owner, Entry.CurrTf, Entry.PrevTf);
        // Guard against teleports (> 8 m in a single tick) sweeping across a whole block.
        if (FVector::DistSquared(Entry.PrevTf.GetLocation(), Entry.CurrTf.GetLocation()) >
            FMath::Square(800.0))
        {
            Entry.PrevTf = Entry.CurrTf;
        }

        FBoundingBox LocalBB;
        if (const FCarlaActor *View = Episode->FindCarlaActor(Owner))
        {
            if (const FActorInfo *Info = View->GetActorInfo())
            {
                LocalBB = Info->BoundingBox;
            }
        }
        if (LocalBB.Extent.X < 20.0f || LocalBB.Extent.Y < 20.0f)
        {
            LocalBB = UBoundingBoxCalculator::GetActorBoundingBox(Owner);
        }
        if (LocalBB.Extent.X > 20.0f && LocalBB.Extent.Y > 20.0f)
        {
            Entry.LocalBoxOrigin = LocalBB.Origin;
            Entry.BoxExtent = LocalBB.Extent;
        }

        Entry.Velocity = Owner->GetVelocity();
        const double SweepDist =
            FVector::Dist(Entry.PrevTf.GetLocation(), Entry.CurrTf.GetLocation());
        Entry.Substeps = FMath::Clamp(FMath::CeilToInt(SweepDist / 30.0) + 1, 1, 6);
        Entry.BroadphaseMid = 0.5 * (Entry.PrevTf.GetLocation() + Entry.CurrTf.GetLocation());
        const double Reach =
            0.5 * SweepDist + Entry.BoxExtent.Size() + Entry.LocalBoxOrigin.Size() + 180.0;
        Entry.BroadphaseRadiusSq = Reach * Reach;
        Monitored.Add(Entry);
    }

    if (Monitored.IsEmpty())
    {
        Sub->CleanupExpiredStandIns(Now);
        return;
    }

    CrowdQuery.ForEachEntityChunk(Context,
        [&Monitored, Sub, Now](FMassExecutionContext &ChunkCtx)
        {
            const int32 Num = ChunkCtx.GetNumEntities();
            const TConstArrayView<FTransformFragment> Transforms =
                ChunkCtx.GetFragmentView<FTransformFragment>();
            const TConstArrayView<FMassVelocityFragment> Velocities =
                ChunkCtx.GetFragmentView<FMassVelocityFragment>();
            const TConstArrayView<FAgentRadiusFragment> Radii =
                ChunkCtx.GetFragmentView<FAgentRadiusFragment>();
            const bool bHasVel = Velocities.Num() == Num;
            const bool bHasRadius = Radii.Num() == Num;

            for (int32 i = 0; i < Num; ++i)
            {
                const FTransform &PedTf = Transforms[i].GetTransform();
                const FVector PedBase = PedTf.GetLocation();
                const FVector PedCenter = PedBase + FVector(0.0, 0.0, kPedHalfHeightCm);
                const float PedRadius =
                    bHasRadius ? FMath::Clamp(Radii[i].Radius, 25.0f, 65.0f) : 34.0f;

                for (const FMonitoredVehicle &MV : Monitored)
                {
                    if (FVector::DistSquared(PedCenter, MV.BroadphaseMid) > MV.BroadphaseRadiusSq)
                    {
                        continue;
                    }

                    bool bHit = false;
                    FVector ContactWorld = PedCenter;
                    FVector NormalWorld = FVector::ForwardVector;

                    for (int32 Step = 0; Step < MV.Substeps; ++Step)
                    {
                        const float Alpha =
                            (MV.Substeps <= 1)
                                ? 1.0f
                                : static_cast<float>(Step) / static_cast<float>(MV.Substeps - 1);
                        FTransform StepTf;
                        StepTf.Blend(MV.PrevTf, MV.CurrTf, Alpha);

                        const FVector LocalPed =
                            StepTf.InverseTransformPosition(PedCenter) - MV.LocalBoxOrigin;
                        if (FMath::Abs(LocalPed.Z) > (MV.BoxExtent.Z + kPedHalfHeightCm))
                        {
                            continue;
                        }

                        const double ClampedX =
                            FMath::Clamp(LocalPed.X, -MV.BoxExtent.X, MV.BoxExtent.X);
                        const double ClampedY =
                            FMath::Clamp(LocalPed.Y, -MV.BoxExtent.Y, MV.BoxExtent.Y);
                        const double Dx = LocalPed.X - ClampedX;
                        const double Dy = LocalPed.Y - ClampedY;
                        const double DistSq2D = Dx * Dx + Dy * Dy;

                        if (DistSq2D <= FMath::Square(static_cast<double>(PedRadius)))
                        {
                            bHit = true;
                            const FVector LocalClosest(
                                ClampedX,
                                ClampedY,
                                FMath::Clamp(LocalPed.Z, -MV.BoxExtent.Z, MV.BoxExtent.Z));
                            ContactWorld =
                                StepTf.TransformPosition(LocalClosest + MV.LocalBoxOrigin);

                            FVector LocalOutward(Dx, Dy, 0.0);
                            if (!LocalOutward.Normalize())
                            {
                                LocalOutward = FVector(
                                    (LocalPed.X >= 0.0) ? 1.0 : -1.0, 0.0, 0.0);
                            }
                            NormalWorld = StepTf.TransformVectorNoScale(LocalOutward).GetSafeNormal();
                            if (NormalWorld.IsNearlyZero())
                            {
                                NormalWorld = MV.CurrTf.GetRotation().GetForwardVector();
                            }
                            break;
                        }
                    }

                    if (!bHit)
                    {
                        continue;
                    }

                    const FMassEntityHandle Entity = ChunkCtx.GetEntity(i);
                    if (!Sub->ShouldEmitContact(MV.Owner, Entity, Now))
                    {
                        continue;
                    }

                    const FVector PedVel = bHasVel ? Velocities[i].Value : FVector::ZeroVector;
                    AActor *StandIn =
                        Sub->AcquireStandInForCrowdEntity(Entity, PedTf, PedVel, PedRadius, Now);
                    if (StandIn == nullptr)
                    {
                        continue;
                    }

                    // ACollisionSensor::OnCollisionEvent multiplies NormalImpulse by 1e-2 (cm -> m).
                    const FVector RelVelCmS = MV.Velocity - PedVel;
                    const float ClosingSpeedCmS = FMath::Max(
                        180.0f,
                        static_cast<float>(FVector::DotProduct(RelVelCmS, NormalWorld)));
                    const FVector NormalImpulseUe =
                        -NormalWorld * (kAssumedPedestrianMassKg * ClosingSpeedCmS);

                    FHitResult Hit(StandIn, nullptr, ContactWorld, -NormalWorld);
                    Hit.Location = ContactWorld;
                    Hit.ImpactPoint = ContactWorld;
                    Hit.Normal = -NormalWorld;
                    Hit.ImpactNormal = -NormalWorld;

                    MV.Owner->OnActorHit.Broadcast(MV.Owner, StandIn, NormalImpulseUe, Hit);
                }
            }
        });

    Sub->CleanupExpiredStandIns(Now);
}
