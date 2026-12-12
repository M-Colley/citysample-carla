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

#include "CarlaParkedVehiclesAndStreamingSubsystem.generated.h"

class AActor;
class IConsoleObject;
class UWorldPartitionStreamingSourceComponent;

/// Exposes all City Sample `FMassTrafficParkedVehicleTag` entities across the
/// entire map via `world.get_environment_objects(carla.CityObjectLabel.Car)` (as well
/// as `Truck` / `Bus` where applicable), and attaches World Partition streaming
/// sources to CARLA actors carrying `role_name="streaming_anchor"` (plus console
/// commands `carla.Streaming.Pin` / `carla.Streaming.ClearPins`) so clients can
/// stream distant districts for `world.cast_ray()` without moving `hero` or `spectator`.
UCLASS()
class CARLAMASSBRIDGE_API UCarlaParkedVehiclesAndStreamingSubsystem : public UTickableWorldSubsystem
{
    GENERATED_BODY()

public:
    struct FParkedEntityRecord
    {
        FMassEntityHandle Entity;
        FTransform Transform;
        int32 StaticMeshDescIndex = INDEX_NONE;
        int16 TemplateActorIndex = INDEX_NONE;
    };

    virtual void Initialize(FSubsystemCollectionBase &Collection) override;
    virtual void Deinitialize() override;

    virtual void Tick(float DeltaTime) override;
    virtual TStatId GetStatId() const override
    {
        RETURN_QUICK_DECLARE_CYCLE_STAT(UCarlaParkedVehiclesAndStreamingSubsystem, STATGROUP_Tickables);
    }
    virtual bool IsTickable() const override;

    bool ShouldRefreshParkedEnvironmentObjects(int32 CurrentParkedCount) const;
    void PublishParkedEnvironmentObjects(const TArray<FParkedEntityRecord> &Records);

    void AddConsoleStreamingPin(const FVector &WorldLocationCm, float RadiusCm);
    /// Streams the World Partition cells along a segment and blocks until they are
    /// active (carla.Streaming.RayAutoStream). Runs before CARLA's ray casts.
    void StreamAlongSegment(UWorld *World, const FVector &Start, const FVector &End);
    void ClearConsoleStreamingPins();

private:
    struct FCachedParkedShape
    {
        FVector LocalOrigin = FVector(0.0f, 0.0f, 78.0f);
        FVector Extent = FVector(240.0f, 100.0f, 78.0f);
        uint8 SemanticLabel = 14;   // carla::rpc::CityObjectLabel::Car
        bool bValid = false;
    };

    FCachedParkedShape ResolveParkedShape(int32 StaticMeshDescIndex, int16 TemplateActorIndex);
    void UpdateActorStreamingAnchors();

    uint64 LastEnvironmentRegistrationsSerial = TNumericLimits<uint64>::Max();
    int32 LastPublishedParkedCount = -1;
    int32 LastPublishedExposeCVar = -1;
    double LastParkedRefreshTime = -10.0;

    TMap<int32, FCachedParkedShape> ParkedMeshShapeCache;

    TMap<FObjectKey, TWeakObjectPtr<UWorldPartitionStreamingSourceComponent>> AttachedAnchorComponents;
    TArray<TWeakObjectPtr<AActor>> ConsolePinActors;
    struct FRayPin
    {
        TWeakObjectPtr<AActor> Actor;
        double ExpiresAt = 0.0;
    };
    /// Streaming sources placed for ray casts, removed after RayStreamKeepSeconds.
    TArray<FRayPin> RayPins;
    bool bRayHookInstalled = false;
    int32 RayStreamBlocks = 0;
    double LastAnchorScanTime = -10.0;

    IConsoleObject *CmdPin = nullptr;
    IConsoleObject *CmdClearPins = nullptr;
};

/// Sweeps `FMassTrafficParkedVehicleTag` chunks and publishes whole-map parked
/// vehicle bounds into CARLA's `UObjectRegister::EnvironmentObjects` whenever
/// the parked population or `EnvironmentObjectsRegistrations` serial changes.
UCLASS()
class CARLAMASSBRIDGE_API UCarlaParkedVehiclesSyncProcessor : public UMassProcessor
{
    GENERATED_BODY()

public:
    UCarlaParkedVehiclesSyncProcessor();

protected:
    virtual void ConfigureQueries(const TSharedRef<FMassEntityManager> &EntityManager) override;
    virtual void Execute(FMassEntityManager &EntityManager,
                         FMassExecutionContext &Context) override;

private:
    FMassEntityQuery ParkedQuery;
};
