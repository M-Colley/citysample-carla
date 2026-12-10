// Copyright (c) 2026 City Sample -> CARLA.
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#include "CarlaMassBridgeSubsystem.h"

#include "CarlaCitySampleLog.h"

#include "Carla/Actor/ActorData.h"
#include "Carla/Actor/ActorDescription.h"
#include "Carla/Actor/ActorInfo.h"
#include "Carla/Actor/ActorRegistry.h"
#include "Carla/Actor/CarlaActor.h"
#include "Carla/Game/CarlaEpisode.h"
#include "Carla/Game/CarlaStatics.h"
#include "Carla/Game/Tagger.h"
#include "Carla/Util/BoundingBox.h"

#include "Components/InstancedStaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "Engine/World.h"
#include "EngineUtils.h"
#include "GameFramework/Pawn.h"
#include "HAL/IConsoleManager.h"

#include "Mass/EntityFragments.h"
#include "MassCommonFragments.h"
#include "MassEntityManager.h"
#include "MassEntitySubsystem.h"
#include "MassMovementFragments.h"
#include "MassRepresentationSubsystem.h"
#include "MassRepresentationTypes.h"
#include "MassSpawner.h"
#include "MassTrafficFragments.h"
#include "MassTrafficSubsystem.h"
#include "MassVisualizer.h"

namespace
{
  namespace crp = carla::rpc;

  static TAutoConsoleVariable<int32> CVarCarlaMassBridgeFollowHero(
      TEXT("carla.MassBridge.FollowHero"),
      1,
      TEXT("Center the Mass traffic/crowd proxy window on an active role_name=hero "
           "vehicle when present, falling back to the spectator pawn.\n"
           "  0: always follow spectator\n"
           "  1: follow hero vehicle if spawned, else spectator (default)"),
      ECVF_Default);

  static TAutoConsoleVariable<int32> CVarCarlaExportObstaclesToMass(
      TEXT("carla.MassBridge.ExportCarlaObstacles"),
      0,
      TEXT("Publish live CARLA vehicles and walkers into Epic's Mass ECS as "
           "FMassTrafficObstacleTag entities. MassTraffic tests these as circles "
           "along a straight forward ray, so a CARLA car in the next lane stopped "
           "Mass cars; carla.MassBridge.RightOfWay replaces this with checks along "
           "each Mass vehicle's lane path.\n"
           "  0: off (default)\n"
           "  1: on (v1.4.0 behaviour)"),
      ECVF_Default);

  static TAutoConsoleVariable<int32> CVarCarlaDisableMassTraffic(
      TEXT("carla.MassBridge.DisableMassTraffic"),
      0,
      TEXT("Despawn City Sample's ambient MassTraffic vehicles (leaving visual "
           "intersection traffic lights intact) so pure CARLA Traffic Manager "
           "runs can be launched via -ExecCmds without editing level spawners.\n"
           "  0: keep MassTraffic enabled (default)\n"
           "  1: despawn MassTraffic & parked Mass vehicles"),
      ECVF_Default);

  static TAutoConsoleVariable<int32> CVarCarlaDisableMassCrowd(
      TEXT("carla.MassBridge.DisableMassCrowd"),
      0,
      TEXT("Despawn City Sample's ambient MassCrowd pedestrians for pure CARLA "
           "walker runs.\n"
           "  0: keep MassCrowd enabled (default)\n"
           "  1: despawn MassCrowd spawners"),
      ECVF_Default);

  static TAutoConsoleVariable<float> CVarCarlaMassCrowdDensityScale(
      TEXT("carla.MassBridge.CrowdDensityScale"),
      -1.0f,
      TEXT("Scale City Sample's ambient MassCrowd pedestrian spawners from -ExecCmds "
           "or at runtime (unlike ai.mass.scalability.SpawnDensityMultiplier, which "
           "must be set in PreInit before AMassSpawner::BeginPlay).\n"
           "  < 0 : leave MassCrowd density untouched (default -1.0)\n"
           "  0.0 : despawn all MassCrowd pedestrians\n"
           "  > 0 : despawn and respawn MassCrowd spawners at this scale (e.g. 0.05)"),
      ECVF_Default);

  bool IsHeroActor(const FCarlaActor *CarlaActor)
  {
    if (CarlaActor == nullptr || CarlaActor->IsDormant() ||
        CarlaActor->GetActorType() != FCarlaActor::ActorType::Vehicle ||
        CarlaActor->GetActor() == nullptr)
    {
      return false;
    }
    const FActorInfo *Info = CarlaActor->GetActorInfo();
    if (Info == nullptr)
    {
      return false;
    }
    if (const FActorAttribute *Role = Info->Description.Variations.Find(TEXT("role_name")))
    {
      return Role->Value.Contains(TEXT("hero")) || Role->Value.Contains(TEXT("ego_vehicle"));
    }
    return false;
  }

  // Fallback dimensions in UNREAL CENTIMETRES when a Mass entity carries neither
  // a valid StaticMeshDescHandle nor FMassTrafficVehicleSimulationParameters.
  const FVector kDefaultVehicleExtent(240.0f, 100.0f, 80.0f);
  const FVector kDefaultWalkerExtent(30.0f, 30.0f, 90.0f);

  void ClassifyVehicleAssetName(const FString &AssetName,
                                bool bIsTrailer,
                                crp::CityObjectLabel &OutLabel,
                                FString &OutTypeSuffix)
  {
    if (AssetName.Contains(TEXT("Bus"), ESearchCase::IgnoreCase))
    {
      OutLabel = crp::CityObjectLabel::Bus;
      OutTypeSuffix = TEXT("bus");
    }
    else if (bIsTrailer || AssetName.Contains(TEXT("Trailer"), ESearchCase::IgnoreCase))
    {
      OutLabel = crp::CityObjectLabel::Truck;
      OutTypeSuffix = TEXT("trailer");
    }
    else if (AssetName.Contains(TEXT("Truck"), ESearchCase::IgnoreCase) ||
             AssetName.Contains(TEXT("Semi"), ESearchCase::IgnoreCase) ||
             AssetName.Contains(TEXT("Delivery"), ESearchCase::IgnoreCase))
    {
      OutLabel = crp::CityObjectLabel::Truck;
      OutTypeSuffix = TEXT("truck");
    }
    else if (AssetName.Contains(TEXT("Van"), ESearchCase::IgnoreCase))
    {
      OutLabel = crp::CityObjectLabel::Car;
      OutTypeSuffix = TEXT("van");
    }
    else
    {
      OutLabel = crp::CityObjectLabel::Car;
      OutTypeSuffix = TEXT("citysample");
    }
  }

  FActorDescription MakeMassProxyDescription(
      UCarlaMassBridgeSubsystem::EProxyKind Kind,
      const FString &TypeSuffix)
  {
    FActorDescription Description;
    // The prefix is load-bearing on the CLIENT: ActorFactory dispatches on the
    // type id, so "vehicle." builds a carla.Vehicle and "walker." a
    // carla.Walker. Keeping "vehicle.mass." as the prefix preserves filter
    // compatibility with existing scripts while distinguishing buses, trucks,
    // vans, trailers, and passenger cars.
    if (Kind == UCarlaMassBridgeSubsystem::EProxyKind::Walker)
    {
      Description.Id = TEXT("walker.mass.citysample");
    }
    else
    {
      const FString Suffix = TypeSuffix.IsEmpty() ? TEXT("citysample") : TypeSuffix;
      Description.Id = FString::Printf(TEXT("vehicle.mass.%s"), *Suffix);
    }
    Description.UId = 0u;
    return Description;
  }
}

UCarlaEpisode *UCarlaMassBridgeSubsystem::GetEpisode() const
{
    return UCarlaStatics::GetCurrentEpisode(GetWorld());
}

UCarlaMassBridgeSubsystem::FCachedMeshShape UCarlaMassBridgeSubsystem::ResolveEntityShape(
    EProxyKind Kind,
    const FEntityShapeHint &Shape)
{
    FCachedMeshShape Result;
    if (Kind == EProxyKind::Walker)
    {
        const float R = (Shape.AgentRadiusCm > 10.0f && Shape.AgentRadiusCm < 120.0f)
                            ? Shape.AgentRadiusCm
                            : kDefaultWalkerExtent.X;
        Result.LocalOrigin = FVector(0.0f, 0.0f, kDefaultWalkerExtent.Z);
        Result.Extent = FVector(R, R, kDefaultWalkerExtent.Z);
        Result.SemanticLabel = static_cast<uint8>(crp::CityObjectLabel::Pedestrians);
        Result.TypeSuffix = TEXT("citysample");
        Result.bValid = true;
        return Result;
    }

    if (Shape.StaticMeshDescIndex != INDEX_NONE)
    {
        if (const FCachedMeshShape *Cached = StaticMeshDescShapeCache.Find(Shape.StaticMeshDescIndex))
        {
            if (Cached->bValid)
            {
                return *Cached;
            }
        }

        if (UWorld *World = GetWorld())
        {
            if (UMassRepresentationSubsystem *RepSub = World->GetSubsystem<UMassRepresentationSubsystem>())
            {
                FMassInstancedStaticMeshInfoArrayView MeshInfos =
                    RepSub->GetMutableInstancedStaticMeshInfos();
                if (MeshInfos.IsValidIndex(Shape.StaticMeshDescIndex))
                {
                    const FStaticMeshInstanceVisualizationDesc &Desc =
                        MeshInfos[Shape.StaticMeshDescIndex].GetDesc();
                    const FTransform DescOffset =
                        Desc.bUseTransformOffset ? Desc.TransformOffset : FTransform::Identity;

                    FBox CombinedBox(ForceInit);
                    FString BestAssetName;
                    for (const FMassStaticMeshInstanceVisualizationMeshDesc &MeshEntry : Desc.Meshes)
                    {
                        const UStaticMesh *Mesh = MeshEntry.Mesh.Get();
                        if (Mesh == nullptr)
                        {
                            continue;
                        }
                        const FTransform LocalToEntity = MeshEntry.LocalTransform * DescOffset;
                        const FBox TransformedBox = Mesh->GetBoundingBox().TransformBy(LocalToEntity);
                        if (TransformedBox.IsValid)
                        {
                            CombinedBox += TransformedBox;
                        }
                        if (BestAssetName.IsEmpty())
                        {
                            BestAssetName = Mesh->GetPathName();
                        }
                    }

                    if (BestAssetName.IsEmpty() && Shape.HighResTemplateActorIndex != INDEX_NONE)
                    {
                        if (TSubclassOf<AActor> TemplateClass =
                                RepSub->GetTemplateActorClass(Shape.HighResTemplateActorIndex))
                        {
                            BestAssetName = TemplateClass->GetPathName();
                        }
                    }

                    if (CombinedBox.IsValid)
                    {
                        const FVector Ext = CombinedBox.GetExtent();
                        if (Ext.X > 40.0f && Ext.Y > 30.0f && Ext.Z > 25.0f)
                        {
                            crp::CityObjectLabel Label = crp::CityObjectLabel::Car;
                            FString Suffix = TEXT("citysample");
                            ClassifyVehicleAssetName(BestAssetName, Shape.bIsTrailer, Label, Suffix);

                            Result.LocalOrigin = CombinedBox.GetCenter();
                            Result.Extent = Ext;
                            Result.SemanticLabel = static_cast<uint8>(Label);
                            Result.TypeSuffix = Suffix;
                            Result.bValid = true;
                            StaticMeshDescShapeCache.Add(Shape.StaticMeshDescIndex, Result);
                            return Result;
                        }
                    }
                }
            }
        }
    }

    // Fallback to MassTraffic simulation dimensions / template actor class when ISM desc is absent.
    FString TemplateName;
    if (UWorld *World = GetWorld())
    {
        if (UMassRepresentationSubsystem *RepSub = World->GetSubsystem<UMassRepresentationSubsystem>())
        {
            const int16 TemplateIdx = (Shape.HighResTemplateActorIndex != INDEX_NONE)
                                          ? Shape.HighResTemplateActorIndex
                                          : Shape.LowResTemplateActorIndex;
            if (TemplateIdx != INDEX_NONE)
            {
                if (TSubclassOf<AActor> TemplateClass = RepSub->GetTemplateActorClass(TemplateIdx))
                {
                    TemplateName = TemplateClass->GetPathName();
                }
            }
        }
    }

    crp::CityObjectLabel FallbackLabel = crp::CityObjectLabel::Car;
    FString FallbackSuffix = TEXT("citysample");
    ClassifyVehicleAssetName(TemplateName, Shape.bIsTrailer, FallbackLabel, FallbackSuffix);

    float HalfLen = kDefaultVehicleExtent.X;
    float HalfWid = kDefaultVehicleExtent.Y;
    if (Shape.SimHalfLengthCm > 50.0f)
    {
        HalfLen = Shape.SimHalfLengthCm;
    }
    else if (Shape.AgentRadiusCm > 80.0f)
    {
        HalfLen = Shape.AgentRadiusCm;
    }
    if (Shape.SimHalfWidthCm > 35.0f)
    {
        HalfWid = Shape.SimHalfWidthCm;
    }
    const float HalfHeight = (FallbackLabel == crp::CityObjectLabel::Bus ||
                              FallbackLabel == crp::CityObjectLabel::Truck ||
                              HalfLen > 340.0f)
                                 ? FMath::Clamp(HalfLen * 0.34f, 110.0f, 185.0f)
                                 : FMath::Clamp(HalfWid * 0.78f, 70.0f, 105.0f);

    if (HalfLen > 450.0f && FallbackLabel == crp::CityObjectLabel::Car)
    {
        FallbackLabel = crp::CityObjectLabel::Truck;
        if (FallbackSuffix == TEXT("citysample"))
        {
            FallbackSuffix = Shape.bIsTrailer ? TEXT("trailer") : TEXT("truck");
        }
    }

    Result.LocalOrigin = FVector(0.0f, 0.0f, HalfHeight);
    Result.Extent = FVector(HalfLen, HalfWid, HalfHeight);
    Result.SemanticLabel = static_cast<uint8>(FallbackLabel);
    Result.TypeSuffix = FallbackSuffix;
    Result.bValid = true;
    return Result;
}

FVector UCarlaMassBridgeSubsystem::GetObserverLocation() const
{
    if (const UCarlaEpisode *Episode = GetEpisode())
    {
        if (CVarCarlaMassBridgeFollowHero.GetValueOnGameThread() != 0)
        {
            if (CachedHeroId != 0)
            {
                const FCarlaActor *Hero = Episode->GetActorRegistry().FindCarlaActor(CachedHeroId);
                if (IsHeroActor(Hero))
                {
                    return Hero->GetActor()->GetActorLocation();
                }
                CachedHeroId = 0;
            }
            const double Now = GetWorld() ? GetWorld()->GetTimeSeconds() : 0.0;
            if (Now - LastHeroScanTime >= 0.5)
            {
                LastHeroScanTime = Now;
                for (const auto &Pair : Episode->GetActorRegistry())
                {
                    const FCarlaActor *Candidate = Pair.Value.Get();
                    if (IsHeroActor(Candidate))
                    {
                        CachedHeroId = Candidate->GetActorId();
                        return Candidate->GetActor()->GetActorLocation();
                    }
                }
            }
        }
        if (const APawn *Spectator = Episode->GetSpectatorPawn())
        {
            return Spectator->GetActorLocation();
        }
    }
    return FVector::ZeroVector;
}

void UCarlaMassBridgeSubsystem::BeginFrame()
{
    SeenThisFrame.Reset();

    if (!bWarnedAboutTrafficManager)
    {
        bWarnedAboutTrafficManager = true;
        UE_LOG(LogCarlaCitySample, Log,
               TEXT("CarlaMassBridge: ENABLED. Mass entities appear in "
                    "world.get_actors() as dormant, READ-ONLY proxies centered "
                    "on the hero vehicle (or spectator)."));
    }
}

void UCarlaMassBridgeSubsystem::SyncEntity(FMassEntityHandle Entity,
                                           const FTransform &Transform,
                                           const FVector &Velocity,
                                           EProxyKind Kind,
                                           const FEntityShapeHint &Shape)
{
    UCarlaEpisode *Episode = GetEpisode();
    if (Episode == nullptr)
    {
        return;
    }
    SeenThisFrame.Add(Entity);

    uint32 *Existing = EntityToActorId.Find(Entity);
    FCarlaActor *CarlaActor = nullptr;

    if (Existing != nullptr)
    {
        CarlaActor = Episode->FindCarlaActor(*Existing);
        if (CarlaActor == nullptr)
        {
            EntityToActorId.Remove(Entity);
            Existing = nullptr;
        }
    }

    if (Existing == nullptr)
    {
        const bool bWalker = (Kind == EProxyKind::Walker);
        const FCachedMeshShape Resolved = ResolveEntityShape(Kind, Shape);

        TSet<crp::CityObjectLabel> Tags;
        Tags.Add(static_cast<crp::CityObjectLabel>(Resolved.SemanticLabel));

        const FBoundingBox Box{
            Resolved.LocalOrigin,
            Resolved.Extent,
            FRotator::ZeroRotator};

        CarlaActor = Episode->GetActorRegistry().RegisterDormant(
            MakeMassProxyDescription(Kind, Resolved.TypeSuffix),
            bWalker ? FCarlaActor::ActorType::Walker
                    : FCarlaActor::ActorType::Vehicle,
            Tags,
            Box,
            GetWorld());
        if (CarlaActor == nullptr)
        {
            return;
        }
        EntityToActorId.Add(Entity, CarlaActor->GetActorId());
    }

    if (FActorData *Data = CarlaActor->GetActorData())
    {
        const FVector NewLocation = Transform.GetLocation();

        FVector DerivedVelocity = Velocity;
        if (DerivedVelocity.IsNearlyZero())
        {
            const double Now = GetWorld() ? GetWorld()->GetTimeSeconds() : 0.0;
            if (const FMassProxyMotion *Prev = EntityMotion.Find(Entity))
            {
                const double Dt = Now - Prev->Time;
                constexpr double kMaxSpeedCmS = 4000.0;   // 144 km/h
                if (Dt > 1.0 / 240.0 && Dt < 0.5)
                {
                    const FVector Delta = NewLocation - Prev->Location;
                    if (Delta.Size() < kMaxSpeedCmS * Dt)
                    {
                        DerivedVelocity = Delta / Dt;
                    }
                }
            }
            EntityMotion.Add(Entity, FMassProxyMotion{NewLocation, Now});
        }

        Data->Location = FDVector(NewLocation);
        Data->Rotation = Transform.GetRotation();
        Data->Scale = Transform.GetScale3D();
        Data->Velocity = DerivedVelocity;
    }
}

void UCarlaMassBridgeSubsystem::EndFrame()
{
    UCarlaEpisode *Episode = GetEpisode();
    if (Episode == nullptr)
    {
        return;
    }

    TArray<FMassEntityHandle> Stale;
    for (const TPair<FMassEntityHandle, uint32> &Pair : EntityToActorId)
    {
        if (!SeenThisFrame.Contains(Pair.Key))
        {
            Stale.Add(Pair.Key);
        }
    }
    for (const FMassEntityHandle &Entity : Stale)
    {
        if (const uint32 *Id = EntityToActorId.Find(Entity))
        {
            Episode->GetActorRegistry().Deregister(*Id);
        }
        EntityToActorId.Remove(Entity);
        EntityMotion.Remove(Entity);
    }
}

void UCarlaMassBridgeSubsystem::RemoveAllProxies()
{
    if (EntityToActorId.IsEmpty())
    {
        return;
    }
    if (UCarlaEpisode *Episode = GetEpisode())
    {
        for (const TPair<FMassEntityHandle, uint32> &Pair : EntityToActorId)
        {
            Episode->GetActorRegistry().Deregister(Pair.Value);
        }
    }
    const int32 Removed = EntityToActorId.Num();
    EntityToActorId.Reset();
    EntityMotion.Reset();
    SeenThisFrame.Reset();
    UE_LOG(LogCarlaCitySample, Log, TEXT("CarlaMassBridge: removed %d proxies"), Removed);
}

bool UCarlaMassBridgeSubsystem::IsTickable() const
{
    if (IsTemplate())
    {
        return false;
    }
    const UWorld *World = GetWorld();
    return World != nullptr &&
           (World->WorldType == EWorldType::Game || World->WorldType == EWorldType::PIE);
}

void UCarlaMassBridgeSubsystem::Tick(float DeltaTime)
{
    ApplyMassPopulationToggles();
    SyncCarlaObstaclesToMass();
    TagDynamicMassVisualizers();
}

void UCarlaMassBridgeSubsystem::TagDynamicMassVisualizers()
{
    UWorld *World = GetWorld();
    if (World == nullptr)
    {
        return;
    }
    const double Now = World->GetTimeSeconds();
    if (Now - LastVisualizerTagTime < 0.5)
    {
        return;
    }
    LastVisualizerTagTime = Now;

    for (TActorIterator<AMassVisualizer> It(World); It; ++It)
    {
        AMassVisualizer *Vis = *It;
        if (!IsValid(Vis))
        {
            continue;
        }
        TInlineComponentArray<UInstancedStaticMeshComponent *> ISMComps(Vis);
        const int32 Count = ISMComps.Num();
        const FObjectKey Key(Vis);
        if (const int32 *Prev = TaggedMassVisualizers.Find(Key))
        {
            if (*Prev == Count)
            {
                continue;
            }
        }
        ATagger::TagActor(*Vis, true);
        TaggedMassVisualizers.Add(Key, Count);
    }
}

void UCarlaMassBridgeSubsystem::ApplyMassPopulationToggles()
{
    UWorld *World = GetWorld();
    if (World == nullptr)
    {
        return;
    }
    UMassEntitySubsystem *EntitySubsystem = World->GetSubsystem<UMassEntitySubsystem>();
    if (EntitySubsystem != nullptr && EntitySubsystem->GetEntityManager().IsProcessing())
    {
        return;
    }

    const bool bWantNoTraffic = (CVarCarlaDisableMassTraffic.GetValueOnGameThread() != 0);
    if (bWantNoTraffic)
    {
        if (!bMassTrafficDisabledApplied)
        {
            if (IConsoleVariable *VScale = IConsoleManager::Get().FindConsoleVariable(TEXT("MassTraffic.NumTrafficVehiclesScale")))
            {
                VScale->Set(0.0f, ECVF_SetByCode);
            }
            if (IConsoleVariable *PScale = IConsoleManager::Get().FindConsoleVariable(TEXT("MassTraffic.NumParkedVehiclesScale")))
            {
                PScale->Set(0.0f, ECVF_SetByCode);
            }
        }

        int32 DespawnedSpawners = 0;
        UMassTrafficSubsystem *TrafficSub = World->GetSubsystem<UMassTrafficSubsystem>();
        const bool bStillHasVehicles =
            !bMassTrafficDisabledApplied ||
            (TrafficSub != nullptr &&
             (TrafficSub->HasTrafficVehicleAgents() || TrafficSub->HasParkedVehicleAgents()));

        if (bStillHasVehicles)
        {
            for (TActorIterator<AMassSpawner> It(World); It; ++It)
            {
                AMassSpawner *Spawner = *It;
                if (!IsValid(Spawner))
                {
                    continue;
                }
                const FString Name = Spawner->GetName();
                if (Name.Contains(TEXT("Intersection")) || Name.Contains(TEXT("Crowd")))
                {
                    continue;
                }
                Spawner->ScaleSpawningCount(0.0f);
                Spawner->DoDespawning();
                ++DespawnedSpawners;
            }
            if (TrafficSub != nullptr)
            {
                TrafficSub->ClearAllTrafficLanes();
            }
            RemoveAllProxies();
            if (!bMassTrafficDisabledApplied && DespawnedSpawners > 0)
            {
                UE_LOG(LogCarlaCitySample, Log,
                       TEXT("CarlaMassBridge: disabled %d MassTraffic vehicle spawner(s)"),
                       DespawnedSpawners);
                bMassTrafficDisabledApplied = true;
            }
        }
    }
    else
    {
        bMassTrafficDisabledApplied = false;
    }

    const bool bWantNoCrowd = (CVarCarlaDisableMassCrowd.GetValueOnGameThread() != 0);
    const float ExplicitCrowdScale = CVarCarlaMassCrowdDensityScale.GetValueOnGameThread();
    const float DesiredCrowdScale = bWantNoCrowd ? 0.0f : ExplicitCrowdScale;
    if (DesiredCrowdScale >= 0.0f)
    {
        if (!FMath::IsNearlyEqual(AppliedCrowdDensityScale, DesiredCrowdScale, 1e-4f))
        {
            int32 UpdatedCrowd = 0;
            for (TActorIterator<AMassSpawner> It(World); It; ++It)
            {
                AMassSpawner *Spawner = *It;
                if (!IsValid(Spawner) || !Spawner->GetName().Contains(TEXT("Crowd")))
                {
                    continue;
                }
                Spawner->DoDespawning();
                Spawner->ScaleSpawningCount(DesiredCrowdScale);
                Spawner->DoSpawning();
                ++UpdatedCrowd;
            }
            if (UpdatedCrowd > 0)
            {
                UE_LOG(LogCarlaCitySample, Log,
                       TEXT("CarlaMassBridge: applied CrowdDensityScale=%.3f across %d MassCrowd spawner(s)"),
                       DesiredCrowdScale, UpdatedCrowd);
                AppliedCrowdDensityScale = DesiredCrowdScale;
                bMassCrowdDisabledApplied = (DesiredCrowdScale == 0.0f);
            }
        }
    }
    else
    {
        if (AppliedCrowdDensityScale >= 0.0f)
        {
            int32 RestoredCrowd = 0;
            for (TActorIterator<AMassSpawner> It(World); It; ++It)
            {
                AMassSpawner *Spawner = *It;
                if (!IsValid(Spawner) || !Spawner->GetName().Contains(TEXT("Crowd")))
                {
                    continue;
                }
                Spawner->DoDespawning();
                Spawner->ScaleSpawningCount(1.0f);
                Spawner->DoSpawning();
                ++RestoredCrowd;
            }
            if (RestoredCrowd > 0)
            {
                UE_LOG(LogCarlaCitySample, Log,
                       TEXT("CarlaMassBridge: restored MassCrowd density (1.0) across %d spawner(s)"),
                       RestoredCrowd);
            }
            AppliedCrowdDensityScale = -1.0f;
        }
        bMassCrowdDisabledApplied = false;
    }
}

void UCarlaMassBridgeSubsystem::SyncCarlaObstaclesToMass()
{
    UWorld *World = GetWorld();
    if (World == nullptr)
    {
        return;
    }
    UMassEntitySubsystem *EntitySubsystem = World->GetSubsystem<UMassEntitySubsystem>();
    if (EntitySubsystem == nullptr)
    {
        return;
    }
    FMassEntityManager &EntityManager = EntitySubsystem->GetMutableEntityManager();
    if (EntityManager.IsProcessing())
    {
        return;
    }

    if (CVarCarlaExportObstaclesToMass.GetValueOnGameThread() == 0)
    {
        RemoveAllObstacleEntities();
        return;
    }

    const UCarlaEpisode *Episode = GetEpisode();
    if (Episode == nullptr)
    {
        return;
    }

    if (!ObstacleArchetype.IsValid())
    {
        const UScriptStruct *Elements[] = {
            FMassTrafficObstacleTag::StaticStruct(),
            FTransformFragment::StaticStruct(),
            FMassVelocityFragment::StaticStruct(),
            FAgentRadiusFragment::StaticStruct(),
        };
        ObstacleArchetype = EntityManager.CreateArchetype(MakeConstArrayView(Elements));
        if (!ObstacleArchetype.IsValid())
        {
            return;
        }
    }

    TSet<uint32> SeenCarlaActors;
    for (const auto &Pair : Episode->GetActorRegistry())
    {
        const FCarlaActor *CarlaActor = Pair.Value.Get();
        if (CarlaActor == nullptr || CarlaActor->IsDormant())
        {
            continue;
        }
        const FCarlaActor::ActorType Type = CarlaActor->GetActorType();
        if (Type != FCarlaActor::ActorType::Vehicle &&
            Type != FCarlaActor::ActorType::Walker)
        {
            continue;
        }
        const AActor *Actor = CarlaActor->GetActor();
        if (!IsValid(Actor))
        {
            continue;
        }

        const uint32 CarlaId = CarlaActor->GetActorId();
        SeenCarlaActors.Add(CarlaId);

        FMassEntityHandle ObsEntity;
        if (const FMassEntityHandle *Existing = CarlaActorToObstacleEntity.Find(CarlaId))
        {
            ObsEntity = *Existing;
        }
        if (!ObsEntity.IsSet() || !EntityManager.IsEntityActive(ObsEntity))
        {
            ObsEntity = EntityManager.CreateEntity(ObstacleArchetype);
            if (!ObsEntity.IsSet())
            {
                continue;
            }
            CarlaActorToObstacleEntity.Add(CarlaId, ObsEntity);
        }

        float RadiusCm = (Type == FCarlaActor::ActorType::Walker) ? 50.0f : 240.0f;
        if (const FActorInfo *Info = CarlaActor->GetActorInfo())
        {
            const float BoxRadius = FMath::Max(Info->BoundingBox.Extent.X, Info->BoundingBox.Extent.Y);
            if (BoxRadius > 10.0f)
            {
                RadiusCm = FMath::Clamp(BoxRadius, 40.0f, 600.0f);
            }
        }

        EntityManager.GetFragmentDataChecked<FTransformFragment>(ObsEntity)
            .SetTransform(Actor->GetActorTransform());
        EntityManager.GetFragmentDataChecked<FMassVelocityFragment>(ObsEntity).Value =
            Actor->GetVelocity();
        EntityManager.GetFragmentDataChecked<FAgentRadiusFragment>(ObsEntity).Radius =
            RadiusCm;
    }

    TArray<uint32> StaleIds;
    for (const TPair<uint32, FMassEntityHandle> &Pair : CarlaActorToObstacleEntity)
    {
        if (!SeenCarlaActors.Contains(Pair.Key))
        {
            StaleIds.Add(Pair.Key);
        }
    }
    for (uint32 StaleId : StaleIds)
    {
        if (const FMassEntityHandle *Handle = CarlaActorToObstacleEntity.Find(StaleId))
        {
            if (Handle->IsSet() && EntityManager.IsEntityActive(*Handle))
            {
                EntityManager.DestroyEntity(*Handle);
            }
        }
        CarlaActorToObstacleEntity.Remove(StaleId);
    }
}

void UCarlaMassBridgeSubsystem::RemoveAllObstacleEntities()
{
    if (CarlaActorToObstacleEntity.IsEmpty())
    {
        return;
    }
    if (UWorld *World = GetWorld())
    {
        if (UMassEntitySubsystem *EntitySubsystem = World->GetSubsystem<UMassEntitySubsystem>())
        {
            FMassEntityManager &EntityManager = EntitySubsystem->GetMutableEntityManager();
            if (!EntityManager.IsProcessing())
            {
                for (const TPair<uint32, FMassEntityHandle> &Pair : CarlaActorToObstacleEntity)
                {
                    if (Pair.Value.IsSet() && EntityManager.IsEntityActive(Pair.Value))
                    {
                        EntityManager.DestroyEntity(Pair.Value);
                    }
                }
            }
        }
    }
    CarlaActorToObstacleEntity.Reset();
}

void UCarlaMassBridgeSubsystem::Deinitialize()
{
    bMassTrafficDisabledApplied = false;
    bMassCrowdDisabledApplied = false;
    AppliedCrowdDensityScale = -1.0f;
    TaggedMassVisualizers.Reset();
    StaticMeshDescShapeCache.Reset();
    RemoveAllObstacleEntities();
    ObstacleArchetype.Reset();
    RemoveAllProxies();
    Super::Deinitialize();
}
