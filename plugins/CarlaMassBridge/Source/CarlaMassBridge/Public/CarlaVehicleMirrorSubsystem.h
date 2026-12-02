// Copyright (c) 2026 City Sample -> CARLA.
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#pragma once

#include "CoreMinimal.h"
#include "Subsystems/WorldSubsystem.h"
#include "UObject/ObjectKey.h"

#include "CarlaVehicleMirrorSubsystem.generated.h"

class ACarlaWheeledVehicle;
class UCarlaEpisode;
class UMaterialInterface;
class UMaterialInstanceDynamic;
class UProceduralMeshComponent;
class USceneCaptureComponent2D;
class UTextureRenderTarget2D;

/// Attaches real-time rear-view and wing-mirror render targets to active CARLA
/// vehicles so interior cockpit cameras, VR rigs, and nearby observers see
/// properly aimed reflections of behind-vehicle traffic, pedestrians, and
/// FastGeo buildings across every CARLA vehicle model and quality tier.
///
/// WHY THIS EXISTS
/// ---------------
///  1. CARLA's vehicle assets have no mirror USceneCaptureComponent2D targets:
///     30+ legacy vehicles bake mirror faces into diffuse MI_*_Interior /
///     MI_*_Details slots (Roughness ~0.6), and even TeslaModel3UE58's metallic
///     M_mirror_inside_0 faces have un-tilted (-X) normals that reflect the
///     cabin B-pillar in the center mirror and nearby asphalt in wing mirrors
///     from the driver's eye position.
///  2. Screen-space reflections miss everything behind the forward camera, and
///     off-screen ray tracing is off on Low/Medium/High quality tiers.
///
/// HOW
/// ---
///  On eligible ACarlaWheeledVehicle actors (prioritizing role_name=hero /
///  ego_vehicle and vehicles near an active CARLA camera sensor or spectator),
///  this subsystem extracts the left wing, center rear-view, and right wing
///  mirror triangle clusters (using explicit "*mirror*" material slots when
///  present and coplanar rear-facing mesh analysis otherwise), overlays a 1.5 mm
///  offset UProceduralMeshComponent carrying horizontally mirrored UVs and the
///  vehicle's semantic segmentation stencil, and feeds it linear HDR radiance
///  (SCS_SceneColorHDRNoAlpha -> RTF_RGBA16f -> Widget3DPassThrough_Opaque) so
///  the observer camera's own Auto-Exposure and ACES tonemapper match outside
///  scene brightness automatically. Captures run only while an observer camera
///  or spectator is within `carla.Mirrors.ActiveDistanceMeters`.
UCLASS()
class CARLAMASSBRIDGE_API UCarlaVehicleMirrorSubsystem : public UTickableWorldSubsystem
{
    GENERATED_BODY()

public:
    virtual void Initialize(FSubsystemCollectionBase &Collection) override;
    virtual void Deinitialize() override;

    virtual void Tick(float DeltaTime) override;
    virtual TStatId GetStatId() const override
    {
        RETURN_QUICK_DECLARE_CYCLE_STAT(UCarlaVehicleMirrorSubsystem, STATGROUP_Tickables);
    }
    virtual bool IsTickable() const override;

    enum class EMirrorSlot : uint8
    {
        Center = 0,
        Left = 1,
        Right = 2,
        Count = 3,
    };

private:
    struct FMirrorSurface
    {
        TWeakObjectPtr<UProceduralMeshComponent> Mesh;
        TWeakObjectPtr<USceneCaptureComponent2D> Capture;
        TWeakObjectPtr<UTextureRenderTarget2D> RenderTarget;
        TWeakObjectPtr<UMaterialInstanceDynamic> Material;
        int32 Width = 0;
        int32 Height = 0;
    };

    struct FVehicleMirrorRig
    {
        TWeakObjectPtr<ACarlaWheeledVehicle> Vehicle;
        FMirrorSurface Mirrors[static_cast<int32>(EMirrorSlot::Count)];
        int32 ActiveMirrorCount = 0;
        bool bBuildAttempted = false;
    };

    UCarlaEpisode *GetEpisode() const;
    void GatherObserverLocations(TArray<FVector> &OutObservers) const;
    bool BuildMirrorRig(ACarlaWheeledVehicle *Vehicle, FVehicleMirrorRig &OutRig);
    void DestroyMirrorRig(FVehicleMirrorRig &Rig);
    void DestroyAllMirrorRigs();

    UPROPERTY(Transient)
    TObjectPtr<UMaterialInterface> BaseMirrorMaterial = nullptr;

    TMap<FObjectKey, FVehicleMirrorRig> VehicleRigs;
    TSet<FObjectKey> UnsupportedVehicles;
};
