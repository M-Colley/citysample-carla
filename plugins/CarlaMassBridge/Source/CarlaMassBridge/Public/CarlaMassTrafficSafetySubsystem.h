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
struct FZoneGraphLaneHandle;
struct FZoneGraphTrafficLaneData;
class UZoneGraphSubsystem;
/// Per-frame tables of the safety processor, reused between frames.
struct FCarlaSafetyScratch;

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

    /// CARLA stop line points of the light that controls each Mass intersection
    /// lane, published by UCarlaTrafficLightSyncProcessor when it binds.
    void ResetStopLines();
    void AddIntersectionLaneStopPoints(const FZoneGraphTrafficLaneData *IntersectionLane,
                                       const TArray<FVector> &Points);
    /// Distance (cm) from the end of Lane back to the CARLA stop line of the light
    /// that controls NextLane, or < 0 when no stop line lies on the lane.
    float GetStopLineSetbackCm(const FZoneGraphLaneHandle &Lane,
                               const FZoneGraphTrafficLaneData *NextLane,
                               const UZoneGraphSubsystem &ZoneGraph);
    /// Mass vehicles held at a CARLA stop line since the last debug log line.
    int32 StopLineStops = 0;

    /// Records where a CARLA vehicle is. It counts as standing from the last time
    /// it moved faster than 0.5 m/s or more than 1.5 m from where it stopped.
    void UpdateCarlaStanding(uint32 CarlaActorId, const FVector2D &Pos, float SpeedCmS, double NowSeconds);
    /// Seconds the CARLA vehicle has stood, 0 if it is unknown or moving.
    float GetCarlaStandingSeconds(uint32 CarlaActorId, double NowSeconds) const;

    /// Mass vehicles that started a lane change around a standing CARLA vehicle
    /// (or back to their lane): exempt from the cut-in cancel until the time.
    void BeginPassing(FMassEntityHandle Entity, double UntilSeconds);
    bool IsPassing(FMassEntityHandle Entity, double NowSeconds) const;
    /// Failed pass attempts are not repeated before the time.
    bool CanAttemptPass(FMassEntityHandle Entity, double NowSeconds) const;
    void DeferPassAttempt(FMassEntityHandle Entity, double UntilSeconds);
    void PrunePassState(double NowSeconds);

    /// Right-of-way statistics since the last debug log line.
    int32 YieldCounts[5] = {0, 0, 0, 0, 0};
    int32 CheckedVehicles = 0;
    double LastDebugLogTime = 0.0;
    /// Wall time of the processor and the frames it ran, since the last debug log line.
    double ProcessorSeconds = 0.0;
    int32 ProcessorFrames = 0;
    /// Lane changes around standing CARLA vehicles since the last debug log line.
    int32 PassesStarted = 0;
    int32 PassReturns = 0;
    /// Why a pass attempt did not start, indexed as the processor's pass result codes.
    int32 PassBlockCounts[8] = {0, 0, 0, 0, 0, 0, 0, 0};
    /// Last yield reason per vehicle, for carla.MassBridge.RightOfWayDebug 2.
    TMap<FMassEntityHandle, uint8> DebugLastYield;

private:
    struct FCarlaStandingState
    {
        FVector2D Anchor = FVector2D::ZeroVector;
        double Since = -1.0;
    };

    TMap<uint32, FCarlaStandingState> CarlaStanding;
    TMap<FMassEntityHandle, double> PassingUntil;
    TMap<FMassEntityHandle, double> PassRetryAt;
    TMap<uint32, double> CarlaVehicleFirstSeenTime;
    TMap<FMassEntityHandle, float> StalledSecondsByEntity;
    TSharedPtr<CarlaRightOfWay::FConflictCache> ConflictCache;
    TMap<const FZoneGraphTrafficLaneData *, TArray<FVector>> StopPointsByIntersectionLane;
    TMap<uint64, float> StopLineSetbackCache;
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
///   3. Returns Mass lane changes that cut in next to a CARLA vehicle to their
///      lane, or lets them finish when that is not possible.
///      A Mass vehicle held by a CARLA vehicle that has stood in its lane for
///      carla.MassBridge.PassStandingCarlaSeconds changes to an adjacent
///      same-direction lane when the gap there allows.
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
    TSharedPtr<FCarlaSafetyScratch> Scratch;
};
