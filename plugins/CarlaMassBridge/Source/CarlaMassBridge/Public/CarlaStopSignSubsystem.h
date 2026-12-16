// Copyright (c) 2026 City Sample -> CARLA.
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#pragma once

#include "CoreMinimal.h"
#include "Engine/EngineTypes.h"
#include "Subsystems/WorldSubsystem.h"
#include "UObject/ObjectKey.h"
#include "UObject/WeakObjectPtr.h"

#include "CarlaStopSignSubsystem.generated.h"

class ACarlaWheeledVehicle;
class ATrafficLightBase;
class ATrafficSignBase;
class AWheeledVehicleAIController;

/// Enforces OpenDRIVE and City Sample 3D `SM_StopSign_A` STOP signs for CARLA
/// Traffic Manager and AI-controlled vehicles.
///
/// WHY THIS EXISTS
/// ---------------
/// 1. `UStopSignComponent::InitializeSign` builds a 3 m trigger box (`BoxLength = 1.5 m`)
///    just 1.5 m upstream of the signal s-coordinate and skips all conflict check boxes
///    when the signal sits on an incoming road (`Map.IsJunction(RoadId) == false`).
/// 2. `TrafficLightStage::Update` ignores non-signalised stop states until the vehicle
///    is within `JUNCTION_LOOK_AHEAD` (5.0 m) of the junction, which is shorter than the
///    braking distance from 30-50 km/h, and `vehicle.get_traffic_light_state()` stays
///    `Green` after exiting any prior traffic light trigger box.
/// 3. City Sample places visible `SM_StopSign_A` instances inside `UFastGeoContainer`
///    primitives that also need matching CARLA `traffic.stop` actors and stop-line logic.
UCLASS()
class CARLAMASSBRIDGE_API UCarlaStopSignSubsystem : public UTickableWorldSubsystem
{
    GENERATED_BODY()

public:
    virtual void Deinitialize() override;

    virtual void Tick(float DeltaTime) override;
    virtual TStatId GetStatId() const override
    {
        RETURN_QUICK_DECLARE_CYCLE_STAT(UCarlaStopSignSubsystem, STATGROUP_Tickables);
    }
    virtual bool IsTickable() const override;

private:
    struct FTopologyApproach
    {
        FVector StopPos = FVector::ZeroVector;
        FVector Dir2D = FVector::ForwardVector;
        FVector JunctionCenter = FVector::ZeroVector;
        float HalfWidthCm = 185.0f;
        int32 JunctionId = -1;
        int32 RoadId = -1;
        int32 LaneId = 0;
    };

    struct FStopApproach
    {
        int32 GroupId = 0;
        FVector StopPos = FVector::ZeroVector;
        FVector Dir2D = FVector::ForwardVector;
        FVector JunctionCenter = FVector::ZeroVector;
        float HalfWidthCm = 185.0f;
        int32 JunctionId = -1;
    };

    struct FVehicleStopTracker
    {
        int32 ActiveGroupId = -1;
        int32 CompletedGroupId = -1;
        float StoppedSeconds = 0.0f;
        float HoldElapsedSeconds = 0.0f;
        FVector CompletedStopPos = FVector::ZeroVector;
    };

    void EnsureMapTopologyCached();
    void RefreshOpenDriveStopSigns();
    void ScanStreamedStopSignProps();
    void ApplyDuplicateStopSignVisibility(int32 HideMode);
    ATrafficLightBase *EnsureSentinelTrafficLight();
    bool IsJunctionClearForVehicle(const ACarlaWheeledVehicle *EgoVehicle,
                                   const FStopApproach &Approach) const;
    void ReleaseAllHeldVehicles();

    bool bTopologyCached = false;
    int32 AppliedHideStopSignMode = -1;
    TArray<FTopologyApproach> TopologyApproaches;
    TArray<FStopApproach> StopApproaches;
    int32 NextApproachGroupId = 1;

    TSet<FObjectKey> ProcessedStopSignActors;
    TSet<FObjectKey> ProcessedStopBoxes;
    TSet<FObjectKey> ScannedFastGeoContainers;
    TSet<FObjectKey> ScannedStaticMeshActors;
    TMap<FObjectKey, bool> AppliedStopSignHiddenState;
    TSet<FObjectKey> SpawnedPropStopSignKeys;
    TMap<FObjectKey, TEnumAsByte<ECollisionEnabled::Type>> OriginalStopSignMeshCollision;
    TArray<FVector> DiscoveredPropLocations;
    TArray<TWeakObjectPtr<ATrafficSignBase>> SpawnedPropStopSigns;

    TMap<FObjectKey, FVehicleStopTracker> VehicleTrackers;
    TWeakObjectPtr<ATrafficLightBase> SentinelTrafficLight;
    uint32 SentinelDormantActorId = 0;

    double LastDiscoveryScanTime = -10.0;
    double LastVisibilityScanTime = -10.0;
};
