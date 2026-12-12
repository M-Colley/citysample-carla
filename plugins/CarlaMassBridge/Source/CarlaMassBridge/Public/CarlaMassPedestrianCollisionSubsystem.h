// Copyright (c) 2026 City Sample -> CARLA.
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#pragma once

#include "CoreMinimal.h"
#include "Mass/EntityHandle.h"
#include "MassProcessor.h"
#include "Subsystems/WorldSubsystem.h"
#include "UObject/ObjectKey.h"
#include "UObject/WeakObjectPtr.h"

#include "CarlaMassPedestrianCollisionSubsystem.generated.h"

class AActor;
class UCarlaEpisode;

/// Manages stand-in walker actors, previous-frame vehicle poses, and per-contact
/// cooldowns so CARLA `sensor.other.collision` sensors fire when a CARLA vehicle
/// contacts City Sample's ECS-driven `MassCrowd` (`FMassCrowdTag`) pedestrians.
UCLASS()
class CARLAMASSBRIDGE_API UCarlaMassPedestrianCollisionSubsystem : public UWorldSubsystem
{
    GENERATED_BODY()

public:
    virtual bool DoesSupportWorldType(const EWorldType::Type WorldType) const override;
    virtual void Deinitialize() override;

    bool GetAndUpdatePrevTransform(AActor *Vehicle,
                                   const FTransform &CurrentTransform,
                                   FTransform &OutPrevTransform);

    bool ShouldEmitContact(AActor *Vehicle, FMassEntityHandle CrowdEntity, double NowSeconds);

    AActor *AcquireStandInForCrowdEntity(FMassEntityHandle CrowdEntity,
                                         const FTransform &PedTransform,
                                         const FVector &PedVelocity,
                                         float PedRadiusCm,
                                         double NowSeconds);

    void CleanupExpiredStandIns(double NowSeconds);

private:
    struct FStandInEntry
    {
        TWeakObjectPtr<AActor> StandInActor;
        uint32 DormantActorId = 0;
        bool bOwnedDormantRegistration = false;
        double LastHitTime = 0.0;
    };

    /// Deregister an owned entry, or detach the stand-in from a reused walker
    /// proxy, then destroy the stand-in.
    static void ReleaseStandIn(const FStandInEntry &Entry, UCarlaEpisode *Episode);

    TMap<FObjectKey, FTransform> PrevVehicleTransforms;
    TMap<TPair<FObjectKey, FMassEntityHandle>, double> RecentContacts;
    TMap<FMassEntityHandle, FStandInEntry> ActiveStandIns;
};

/// Sweeps `FMassCrowdTag` pedestrians in `PostPhysics` whenever one or more
/// `ACollisionSensor` actors exist in the world, testing swept vehicle OBBs
/// against crowd pedestrian capsules and broadcasting `OwnerVehicle->OnActorHit`.
UCLASS()
class CARLAMASSBRIDGE_API UCarlaMassPedestrianCollisionProcessor : public UMassProcessor
{
    GENERATED_BODY()

public:
    UCarlaMassPedestrianCollisionProcessor();

protected:
    virtual void ConfigureQueries(const TSharedRef<FMassEntityManager> &EntityManager) override;
    virtual void Execute(FMassEntityManager &EntityManager,
                         FMassExecutionContext &Context) override;

private:
    FMassEntityQuery CrowdQuery;
};
