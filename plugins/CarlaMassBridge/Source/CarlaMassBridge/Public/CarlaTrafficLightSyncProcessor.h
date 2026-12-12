// Copyright (c) 2026 City Sample -> CARLA.
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#pragma once

#include "CoreMinimal.h"
#include "Mass/EntityHandle.h"
#include "MassProcessor.h"
#include "UObject/ObjectKey.h"
#include "UObject/WeakObjectPtr.h"

#include "CarlaTrafficLightSyncProcessor.generated.h"

class ATrafficLightBase;
class ATrafficLightGroup;
class UTrafficLightComponent;
class UTrafficLightController;
struct FZoneGraphTrafficLaneData;

/// Runs in EndPhysics immediately BEFORE UMassTrafficUpdateIntersectionsProcessor
/// (after MassTrafficMovement cleared bIsVehicleReadyToUseLane in DuringPhysics)
/// so signalised intersections never skip their 3 s Yellow clearance phase or
/// strobe across periods in light/empty ambient Mass traffic.
UCLASS()
class CARLAMASSBRIDGE_API UCarlaTrafficLightActuationProcessor : public UMassProcessor
{
    GENERATED_BODY()

public:
    UCarlaTrafficLightActuationProcessor();

protected:
    virtual void ConfigureQueries(const TSharedRef<FMassEntityManager> &EntityManager) override;
    virtual void Execute(FMassEntityManager &EntityManager,
                         FMassExecutionContext &Context) override;

private:
    FMassEntityQuery IntersectionQuery;
    TSet<FMassEntityHandle> RepairedIntersections;
    /// Seconds each signalised intersection has waited with its period expired.
    TMap<FMassEntityHandle, float> ExpiredPeriodSeconds;
    int32 ForcedPeriodAdvances = 0;
    int32 ReleasedHeldPeriods = 0;
    TWeakObjectPtr<UWorld> ActuatedWorld;
};

/// Synchronises Epic's MassTraffic intersection signals (`FMassTrafficIntersectionFragment`
/// and `FMassTrafficLight`) with CARLA's OpenDRIVE traffic light actors (`ATrafficLightBase`,
/// `UTrafficLightComponent`, and `ATrafficLightGroup`).
///
/// WHY THIS EXISTS
/// ---------------
/// City Sample renders its overhead traffic lights through Mass ECS (`UMassTrafficUpdateIntersectionsProcessor`
/// and `UMassTrafficLightUpdateCustomVisualizationProcessor`), whereas CARLA drives vehicles
/// and `vehicle.get_traffic_light_state()` from `ATrafficLightGroup` timers spawned out of
/// OpenDRIVE `<signal type="1000001">` records. Worse, Epic's intersections are demand-actuated
/// (`FZoneGraphTrafficLaneData::bIsVehicleReadyToUseLane`) and ignore CARLA vehicles, so in
/// light ambient traffic Epic's visible overhead lights stay red or skip phases while CARLA's
/// independent timer turns green.
///
/// MODES (`carla.MassBridge.SyncTrafficLights`, default 1)
/// -------------------------------------------------------
///   0 : Off (independent MassTraffic and CARLA timers).
///   1 : Mass -> CARLA (default). Freezes CARLA's `ATrafficLightGroup` timers, actuates
///       signalised Mass intersections for approaching CARLA vehicles and within camera
///       range so phases cycle cleanly even in light traffic, and mirrors Epic's live
///       `Red` / `Yellow` / `Green` state onto CARLA's `UTrafficLightComponent` every frame.
///       Automatically falls back to CARLA -> Mass visual sync when MassTraffic vehicles
///       are despawned (`carla.MassBridge.DisableMassTraffic 1`).
///   2 : CARLA -> Mass. Unfreezes CARLA's `ATrafficLightGroup` timers (and honours Python
///       `traffic_light.set_state(...)` / `freeze(...)` calls) while writing CARLA's live
///       signal state onto Epic's overhead `FMassTrafficLight` instances and intersection lanes.
UCLASS()
class CARLAMASSBRIDGE_API UCarlaTrafficLightSyncProcessor : public UMassProcessor
{
    GENERATED_BODY()

public:
    UCarlaTrafficLightSyncProcessor();

protected:
    virtual void ConfigureQueries(const TSharedRef<FMassEntityManager> &EntityManager) override;
    virtual void Execute(FMassEntityManager &EntityManager,
                         FMassExecutionContext &Context) override;

private:
    struct FSignalBinding
    {
        TWeakObjectPtr<ATrafficLightBase> CarlaLight;
        TWeakObjectPtr<UTrafficLightComponent> CarlaComponent;
        FMassEntityHandle IntersectionEntity;
        int32 TrafficLightIndex = INDEX_NONE;
        TArray<FZoneGraphTrafficLaneData *> ControlledLanes;
        /// CARLA stop line points, one per lane of the light's trigger volume.
        TArray<FVector> StopLinePoints;
        double YellowStartedWorldTime = -100.0;
        double HoldYellowUntilWorldTime = -1.0;
    };

    struct FCrosswalkRecord
    {
        int32 CrosswalkLaneIndex = INDEX_NONE;
        TArray<int32> WaitingLaneIndices;
        TArray<FZoneGraphTrafficLaneData *> ConflictingVehicleLanes;
        /// Crowd lane length, kerb to kerb (cm).
        float LengthCm = 0.0f;
        /// Mode 2 state applied last frame, kept while the CARLA plan is unreadable.
        bool bOpen = false;
        /// Set once a crossing approach has been seen green or yellow, so the
        /// red window is measured from its start.
        bool bConflictWasOpen = false;
        bool bWarnedWindowTooShort = false;
    };

    struct FBoundIntersectionInfo
    {
        FMassEntityHandle Entity;
        TArray<FZoneGraphTrafficLaneData *> AllVehicleLanes;
        TArray<FCrosswalkRecord> Crosswalks;
    };

    void RebuildBindingsIfNeeded(UWorld *World,
                                 FMassEntityManager &EntityManager,
                                 FMassExecutionContext &Context);
    void SetManagedGroupsFrozen(bool bFreeze);
    void ApplyDuplicatePoleVisibility(bool bHideDuplicates);
    /// Mode 2 pedestrian minimum green (carla.MassBridge.CrosswalkMinGreen).
    void ApplyCrosswalkMinimumGreen();
    void RestoreCrosswalkTiming();

    struct FOriginalControllerTimes
    {
        TWeakObjectPtr<UTrafficLightController> Controller;
        float Green = 0.0f;
        float Yellow = 0.0f;
        float Red = 0.0f;
    };
    /// CARLA controller times before ApplyCrosswalkMinimumGreen changed them.
    TMap<FObjectKey, FOriginalControllerTimes> OriginalControllerTimes;
    /// Bindings generation, walk speed and margin of the last application.
    FVector3f AppliedCrosswalkTimingKey = FVector3f(-1.0f);
    int32 BindingsGeneration = 0;

    FMassEntityQuery IntersectionQuery;

    TArray<FSignalBinding> Bindings;
    TArray<FBoundIntersectionInfo> BoundIntersections;
    TSet<TWeakObjectPtr<ATrafficLightGroup>> ManagedGroups;
    TSet<FObjectKey> ResizedTriggerBoxes;
    /// Stop line point of each CARLA trigger box, taken before the box is resized.
    TMap<FObjectKey, FVector> BoxStopPoints;
    TWeakObjectPtr<UWorld> BoundWorld;
    int32 BoundCarlaLightCount = 0;
    int32 BoundMassIntersectionCount = 0;
    double LastRebuildAttemptTime = -10.0;
    bool bGroupsFrozenBySync = false;
    bool bDuplicatesHidden = false;
};
