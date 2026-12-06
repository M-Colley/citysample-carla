// Copyright (c) 2026 City Sample -> CARLA.
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#pragma once

#include "CoreMinimal.h"
#include "Mass/EntityHandle.h"
#include "MassProcessor.h"
#include "Subsystems/WorldSubsystem.h"

#include "CarlaMassTrafficSafetySubsystem.generated.h"

/// Tracks CARLA vehicle spawn times and stalled/damaged MassTraffic entities for
/// `UCarlaMassTrafficSafetyProcessor`.
UCLASS()
class CARLAMASSBRIDGE_API UCarlaMassTrafficSafetySubsystem : public UWorldSubsystem
{
    GENERATED_BODY()

public:
    virtual bool DoesSupportWorldType(const EWorldType::Type WorldType) const override;
    virtual void Deinitialize() override;

    double GetOrRecordVehicleSpawnTime(uint32 CarlaActorId, double NowSeconds);
    void PruneCarlaVehicles(const TSet<uint32> &LiveIds);

    float AccumulateStallTime(FMassEntityHandle Entity, float DeltaSeconds, bool bStalledOrDamaged);
    void ClearEntityStall(FMassEntityHandle Entity);

private:
    TMap<uint32, double> CarlaVehicleFirstSeenTime;
    TMap<FMassEntityHandle, float> StalledSecondsByEntity;
};

/// Prevents collisions and multi-hour intersection gridlock between Epic's
/// `MassTraffic` vehicles and CARLA vehicles:
///   1. Recycles overlapping or fast-approaching same-lane Mass vehicles behind newly
///      spawned CARLA vehicles (`UMassTrafficRecycleVehiclesOverlappingPlayersProcessor`
///      is disabled in MassTraffic by default and ignores CARLA vehicles).
///   2. Injects swept trajectory conflict distances (`TimeToCollidingObstacle`,
///      `DistanceToCollidingObstacle`, and emergency speed caps) ahead of CARLA
///      vehicles crossing unsignalised or wide multi-lane intersections where
///      `UMassTrafficFindObstaclesProcessor` misses upstream cross-traffic.
///   3. Cancels Mass lane-change cut-ins directly into lanes occupied by a CARLA vehicle.
///   4. Recycles damaged or intersection-stalled Mass vehicles during long runs.
UCLASS()
class CARLAMASSBRIDGE_API UCarlaMassTrafficSafetyProcessor : public UMassProcessor
{
    GENERATED_BODY()

public:
    UCarlaMassTrafficSafetyProcessor();

protected:
    virtual void ConfigureQueries(const TSharedRef<FMassEntityManager> &EntityManager) override;
    virtual void Execute(FMassEntityManager &EntityManager,
                         FMassExecutionContext &Context) override;

private:
    FMassEntityQuery TrafficVehicleQuery;
    FMassEntityQuery ParkedVehicleQuery;
};
