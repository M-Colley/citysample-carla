// Copyright (c) 2026 City Sample -> CARLA.
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#pragma once

#include "CoreMinimal.h"
#include "Subsystems/WorldSubsystem.h"
// FMassEntityHandle moved to MassCore in 5.8: MassEntityHandle.h and
// MassEntityTypes.h are deprecated stubs that compile out entirely at
// IncludeOrderVersion.Latest, which this project uses.
#include "Mass/EntityHandle.h"
#include "MassArchetypeTypes.h"
#include "UObject/ObjectKey.h"

#include "CarlaMassBridgeSubsystem.generated.h"

class UCarlaEpisode;
class FCarlaActor;
struct FActorDescription;
enum class EProxyRequest : uint8;

/// Mirrors Epic's MassTraffic entities into CARLA's actor registry.
///
/// WHY THIS EXISTS
/// ---------------
/// City Sample's traffic is Mass ECS entities, not Actors.
/// UMassTrafficVehicleVisualizationTrait only ever gives ~50 of them a real
/// AActor (LODMaxCount High=10, Medium=40), and *which* 50 churns every few
/// frames as the LOD viewer moves. So `world.get_actors()` reported 3 actors
/// while the camera rendered hundreds of cars: every one of those was a silent
/// false negative in any ground-truth label a student generated.
///
/// HOW
/// ---
/// CARLA's registry does not need an AActor for the *lifetime* of an entry,
/// only at creation. FCarlaActor already supports a fully actorless
/// representation - carla::rpc::ActorState::Dormant with TheActor == nullptr -
/// and FWorldObserver::BroadcastTick already serialises transform, velocity and
/// vehicle data straight out of FActorData for those. So we register one
/// dormant proxy per Mass entity and refresh its FActorData each frame.
///
/// LIMITS (read before enabling)
/// -----------------------------
///  * Control depends on `carla.MassBridge.ProxyControl`. At 0 the proxies are
///    read-only: control calls write FActorData that this subsystem overwrites
///    on the next frame, and destroy() answers an error. At 1 destroy() recycles
///    the Mass vehicle or removes the pedestrian. At 2 (default) the first call
///    that changes a proxy replaces it by a stock CARLA vehicle or walker with
///    the same actor id (role_name=mass_handover) and the Mass entity is
///    recycled or removed.
///  * Disabled by default. Enable with `carla.MassBridge.Enable 1`, which is
///    read every frame so it can be flipped at runtime; turning it off
///    deregisters every proxy, returning the registry to its baseline.
UCLASS()
class CARLAMASSBRIDGE_API UCarlaMassBridgeSubsystem : public UTickableWorldSubsystem
{
    GENERATED_BODY()

public:
    //~ Begin USubsystem
    virtual void Deinitialize() override;
    //~ End USubsystem

    //~ Begin FTickableGameObject
    /// Game-thread tick outside Mass processing scopes: syncs live CARLA vehicles
    /// and walkers into MassTraffic obstacle entities (`carla.MassBridge.ExportCarlaObstacles`)
    /// so Epic's ambient Mass traffic brakes for CARLA actors, and applies runtime
    /// `carla.MassBridge.DisableMassTraffic` / `DisableMassCrowd` toggles.
    virtual void Tick(float DeltaTime) override;
    virtual TStatId GetStatId() const override
    {
        RETURN_QUICK_DECLARE_CYCLE_STAT(UCarlaMassBridgeSubsystem, STATGROUP_Tickables);
    }
    virtual bool IsTickable() const override;
    //~ End FTickableGameObject

    /// Where to measure "near" from, in world space.
    ///
    /// Prefers an active `role_name=hero` / `ego_vehicle` actor when
    /// `carla.MassBridge.FollowHero` is non-zero (default), falling back to the
    /// CARLA spectator pawn and then the world origin.
    FVector GetObserverLocation() const;

    /// Called by the processor before it sweeps entities.
    void BeginFrame();

    /// What kind of CARLA actor an entity is mirrored as. City Sample runs two
    /// independent Mass populations - MassTraffic vehicles and the MassCrowd
    /// pedestrians - and the CARLA client builds a different Python class from
    /// each type-id prefix, so the two cannot share one description.
    enum class EProxyKind : uint8
    {
        Vehicle,
        Walker,
    };

    /// Per-entity representation and simulation dimension hints read from Mass ECS
    /// so each mirrored vehicle/trailer reports its actual 3D mesh bounding box
    /// and semantic class (`Car` / `Truck` / `Bus`) instead of a single generic sedan box.
    struct FEntityShapeHint
    {
        int32 StaticMeshDescIndex = INDEX_NONE;
        int16 HighResTemplateActorIndex = INDEX_NONE;
        int16 LowResTemplateActorIndex = INDEX_NONE;
        float SimHalfLengthCm = 0.0f;
        float SimHalfWidthCm = 0.0f;
        float AgentRadiusCm = 0.0f;
        bool bIsTrailer = false;
    };

    /// Register (or refresh) the proxy for one Mass entity.
    void SyncEntity(FMassEntityHandle Entity, const FTransform &Transform,
                    const FVector &Velocity,
                    EProxyKind Kind = EProxyKind::Vehicle,
                    const FEntityShapeHint &Shape = FEntityShapeHint{});

    /// Deregister proxies whose entity was not seen this frame.
    void EndFrame();

    /// Drop every proxy. Called when the CVar goes to 0 and on Deinitialize,
    /// so switching the bridge off truly restores the baseline registry rather
    /// than freezing hundreds of stale actors in it.
    void RemoveAllProxies();

    int32 NumProxies() const { return EntityToActorId.Num(); }

    /// Answer a UCarlaEpisode::ExternalProxyHandler request for proxy @a ActorId.
    /// Destroy removes the proxy and its Mass entity (CVar ProxyControl >= 1).
    /// TakeControl hands the proxy over to a stock CARLA actor (ProxyControl 2).
    /// Returns true when the request was carried out.
    bool HandleProxyRequest(uint32 ActorId, EProxyRequest Request);
    int32 NumExportedObstacles() const { return CarlaActorToObstacleEntity.Num(); }

private:
    struct FCachedMeshShape
    {
        FVector LocalOrigin = FVector::ZeroVector;
        FVector Extent = FVector(240.0f, 100.0f, 80.0f);
        uint8 SemanticLabel = 0;
        FString TypeSuffix;
        bool bValid = false;
    };

    UCarlaEpisode *GetEpisode() const;

    /// Install / remove this subsystem as the episode's ExternalProxyHandler.
    void BindProxyHandler();
    void UnbindProxyHandler();

    /// Replace the proxy by a stock CARLA actor with the same id, then recycle
    /// or remove the Mass entity. False leaves proxy and entity untouched.
    bool HandOver(uint32 ActorId);

    /// Drop the proxy's registry entry (and its sleeping children) and both maps.
    void ForgetProxy(UCarlaEpisode &Episode, uint32 ActorId);

    /// Take a Mass entity out of play: recycle a traffic vehicle, destroy a
    /// pedestrian. Deferred to Tick while Mass is processing.
    void RemoveMassEntity(FMassEntityHandle Entity, bool bWalker);

    /// Stock blueprint of the CARLA actor that replaces a proxy.
    bool MakeHandoverDescription(const UCarlaEpisode &Episode, const FCarlaActor &Proxy,
                                 FActorDescription &OutDescription);
    FCachedMeshShape ResolveEntityShape(EProxyKind Kind, const FEntityShapeHint &Shape);
    void SyncCarlaObstaclesToMass();
    void RemoveAllObstacleEntities();
    void ApplyMassPopulationToggles();
    void TagDynamicMassVisualizers();

    /// Mass entity -> CARLA actor id.
    TMap<FMassEntityHandle, uint32> EntityToActorId;

    /// CARLA actor id -> Mass entity, the reverse of EntityToActorId.
    TMap<uint32, FMassEntityHandle> ActorIdToEntity;

    /// Episode whose ExternalProxyHandler points at this subsystem.
    TWeakObjectPtr<UCarlaEpisode> BoundEpisode;

    /// Entities whose removal was requested while Mass was processing.
    struct FPendingRemoval
    {
        FMassEntityHandle Entity;
        bool bWalker = false;
    };
    TArray<FPendingRemoval> PendingRemovals;

    /// Half extents (cm, length >= width) of the stock vehicle blueprints, by id.
    TMap<FString, FVector2D> BlueprintExtentCache;

    /// Cached bounds and semantic tags per UMassRepresentationSubsystem StaticMeshDescIndex.
    TMap<int32, FCachedMeshShape> StaticMeshDescShapeCache;

    /// Live CARLA actor id -> Mass obstacle entity (`FMassTrafficObstacleTag`).
    TMap<uint32, FMassEntityHandle> CarlaActorToObstacleEntity;
    FMassArchetypeHandle ObstacleArchetype;

    bool bMassTrafficDisabledApplied = false;
    bool bMassCrowdDisabledApplied = false;
    float AppliedCrowdDensityScale = -1.0f;

    /// Last known pose, used to differentiate a velocity. MassTraffic vehicles
    /// have no FMassVelocityFragment, so there is nothing to read directly.
    struct FMassProxyMotion
    {
        FVector Location = FVector::ZeroVector;
        double Time = 0.0;
    };
    TMap<FMassEntityHandle, FMassProxyMotion> EntityMotion;

    /// Entities seen during the current sweep.
    TSet<FMassEntityHandle> SeenThisFrame;

    /// Cached active hero actor id for GetObserverLocation().
    mutable uint32 CachedHeroId = 0;
    mutable double LastHeroScanTime = -1.0;

    /// Component counts of AMassVisualizer actors already tagged for semantic segmentation.
    TMap<FObjectKey, int32> TaggedMassVisualizers;
    double LastVisualizerTagTime = -10.0;

    /// Logged once when the bridge begins mirroring entities.
    bool bWarnedAboutTrafficManager = false;
};
