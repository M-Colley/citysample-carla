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

namespace CarlaRightOfWay
{
class FConflictCache;
}

/// Tracks CARLA vehicle spawn times, stalled/damaged MassTraffic entities and
/// the intersection-lane conflict table for `UCarlaMassTrafficSafetyProcessor`.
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

    CarlaRightOfWay::FConflictCache &GetConflictCache();

    /// Right-of-way statistics since the last debug log line.
    int32 YieldCounts[5] = {0, 0, 0, 0, 0};
    int32 CheckedVehicles = 0;
    double LastDebugLogTime = 0.0;
    /// Last yield reason per vehicle, for carla.MassBridge.RightOfWayDebug 2.
    TMap<FMassEntityHandle, uint8> DebugLastYield;

private:
    TMap<uint32, double> CarlaVehicleFirstSeenTime;
    TMap<FMassEntityHandle, float> StalledSecondsByEntity;
    TSharedPtr<CarlaRightOfWay::FConflictCache> ConflictCache;
};

/// Keeps Epic's `MassTraffic` vehicles from driving into CARLA vehicles,
/// pedestrians and each other where MassTraffic itself has no rule:
///   1. Right of way along each vehicle's actual ZoneGraph path: follow CARLA
///      vehicles ahead in that path, stop 1.5 m behind standing ones (2 m
///      before standing pedestrians), yield to CARLA vehicles, CARLA walkers
///      and MassCrowd pedestrians predicted to cross it (CARLA vehicles along
///      their current yaw rate), and at intersections yield to conflicting Mass
///      vehicles by priority (vehicles clearing the junction, then straight,
///      right, left; a vehicle already in the conflict area always goes first).
///      A permissive left turn waits before the oncoming lanes. A CARLA car in
///      another lane is not in the path and is ignored. Stops go through
///      MassTraffic's obstacle braking, following through its next-vehicle gap.
///   2. Recycles overlapping or fast-approaching same-lane Mass vehicles
///      behind newly spawned CARLA vehicles.
///   3. Cancels Mass lane-change cut-ins next to a CARLA vehicle.
///   4. Recycles damaged or intersection-stalled Mass vehicles during long
///      runs. A vehicle waiting for right of way is not stalled.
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
    FMassEntityQuery CrowdQuery;
};
