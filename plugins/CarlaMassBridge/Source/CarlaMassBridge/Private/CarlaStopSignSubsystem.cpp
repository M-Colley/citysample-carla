// Copyright (c) 2026 City Sample -> CARLA.
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#include "CarlaStopSignSubsystem.h"

#include "CarlaCitySampleLog.h"

#include "Carla/Actor/ActorDescription.h"
#include "Carla/Actor/ActorRegistry.h"
#include "Carla/Actor/CarlaActor.h"
#include "Carla/Game/CarlaEpisode.h"
#include "Carla/Game/CarlaGameModeBase.h"
#include "Carla/Game/CarlaStatics.h"
#include "Carla/Traffic/StopSignComponent.h"
#include "Carla/Traffic/TrafficLightBase.h"
#include "Carla/Traffic/TrafficLightComponent.h"
#include "Carla/Traffic/TrafficLightManager.h"
#include "Carla/Traffic/TrafficLightState.h"
#include "Carla/Traffic/TrafficSignBase.h"
#include "Carla/Util/BoundingBox.h"
#include "Carla/Vehicle/CarlaWheeledVehicle.h"
#include "Carla/Vehicle/WheeledVehicleAIController.h"

#include "FastGeoContainer.h"
#include "FastGeoInstancedStaticMeshComponent.h"
#include "FastGeoPrimitiveComponent.h"
#include "FastGeoStaticMeshComponent.h"

#include "Components/BoxComponent.h"
#include "Components/InstancedStaticMeshComponent.h"
#include "Components/PrimitiveComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "Engine/World.h"
#include "EngineUtils.h"
#include "HAL/IConsoleManager.h"
#include "UObject/UObjectIterator.h"

namespace
{
  namespace crp = carla::rpc;

  static TAutoConsoleVariable<int32> CVarCarlaEnforceStopSigns(
      TEXT("carla.MassBridge.EnforceStopSigns"),
      1,
      TEXT("Enforce mandatory stop-and-yield behaviour at OpenDRIVE and City Sample "
           "SM_StopSign_A approaches for CARLA vehicles.\n"
           "  0: off\n"
           "  1: on (default)"),
      ECVF_Default);

  static TAutoConsoleVariable<int32> CVarCarlaHideDuplicateStopSigns(
      TEXT("carla.MassBridge.HideDuplicateCarlaStopSigns"),
      1,
      TEXT("Hide CARLA's OpenDRIVE-spawned STOP sign meshes (BP_Stop01) while keeping "
           "the traffic.stop actors, landmarks, and trigger boxes intact. City Sample "
           "already places native SM_StopSign_A props at STOP approaches.\n"
           "  0: show CARLA BP_Stop01 meshes\n"
           "  1: hide all CARLA OpenDRIVE BP_Stop01 meshes and disable their mesh collision (default)\n"
           "  2: hide only BP_Stop01 meshes with a streamed SM_StopSign_A prop within 5 m (2 m Z)"),
      ECVF_Default);

  bool IsStopSignMeshAsset(const UStaticMesh *Mesh)
  {
    static const FName CitySampleStopSignMeshName(TEXT("SM_StopSign_A"));
    return Mesh != nullptr && Mesh->GetFName() == CitySampleStopSignMeshName;
  }

  bool HasNearbyNativeStopProp(const FVector &SignPos, TConstArrayView<FVector> PropLocations)
  {
    // Both pole placements vary by kerb position. The height check keeps
    // signs on an overpass from masking signs on the road below.
    constexpr double MaxPoleSeparationCm = 500.0;
    constexpr double MaxHeightDifferenceCm = 200.0;
    return PropLocations.ContainsByPredicate([&](const FVector &PropPos)
        {
          return FMath::Abs(SignPos.Z - PropPos.Z) <= MaxHeightDifferenceCm &&
                 FVector::DistSquared2D(SignPos, PropPos) <= FMath::Square(MaxPoleSeparationCm);
        });
  }
}

bool UCarlaStopSignSubsystem::IsTickable() const
{
    if (IsTemplate())
    {
        return false;
    }
    const UWorld *World = GetWorld();
    return World != nullptr &&
           (World->WorldType == EWorldType::Game || World->WorldType == EWorldType::PIE);
}

void UCarlaStopSignSubsystem::Deinitialize()
{
    ReleaseAllHeldVehicles();

    UWorld *World = GetWorld();
    UCarlaEpisode *Episode = World ? UCarlaStatics::GetCurrentEpisode(World) : nullptr;

    if (SentinelDormantActorId != 0 && Episode != nullptr)
    {
        Episode->GetActorRegistry().Deregister(SentinelDormantActorId);
    }
    SentinelDormantActorId = 0;

    if (ATrafficLightBase *Sentinel = SentinelTrafficLight.Get())
    {
        if (IsValid(Sentinel))
        {
            Sentinel->Destroy();
        }
    }
    SentinelTrafficLight.Reset();

    for (const TWeakObjectPtr<ATrafficSignBase> &WeakSign : SpawnedPropStopSigns)
    {
        if (ATrafficSignBase *Sign = WeakSign.Get())
        {
            if (Episode != nullptr)
            {
                if (FCarlaActor *View = Episode->FindCarlaActor(Sign))
                {
                    Episode->GetActorRegistry().Deregister(View->GetActorId());
                }
            }
            if (IsValid(Sign))
            {
                Sign->Destroy();
            }
        }
    }
    SpawnedPropStopSigns.Reset();

    bTopologyCached = false;
    AppliedHideStopSignMode = -1;
    TopologyApproaches.Reset();
    StopApproaches.Reset();
    ProcessedStopSignActors.Reset();
    ProcessedStopBoxes.Reset();
    ScannedFastGeoContainers.Reset();
    ScannedStaticMeshActors.Reset();
    AppliedStopSignHiddenState.Reset();
    SpawnedPropStopSignKeys.Reset();
    OriginalStopSignMeshCollision.Reset();
    DiscoveredPropLocations.Reset();
    VehicleTrackers.Reset();
    LastDiscoveryScanTime = -10.0;
    LastVisibilityScanTime = -10.0;

    Super::Deinitialize();
}

void UCarlaStopSignSubsystem::ReleaseAllHeldVehicles()
{
    UWorld *World = GetWorld();
    if (World == nullptr)
    {
        return;
    }
    ATrafficLightBase *Sentinel = SentinelTrafficLight.Get();
    for (TActorIterator<ACarlaWheeledVehicle> It(World); It; ++It)
    {
        ACarlaWheeledVehicle *Vehicle = *It;
        if (!IsValid(Vehicle))
        {
            continue;
        }
        AWheeledVehicleAIController *Controller =
            Cast<AWheeledVehicleAIController>(Vehicle->GetController());
        if (Controller != nullptr && Sentinel != nullptr &&
            Controller->GetTrafficLight() == Sentinel)
        {
            Controller->SetTrafficLight(nullptr);
            Controller->SetTrafficLightState(ETrafficLightState::Green);
        }
    }
}

ATrafficLightBase *UCarlaStopSignSubsystem::EnsureSentinelTrafficLight()
{
    if (ATrafficLightBase *Existing = SentinelTrafficLight.Get())
    {
        if (IsValid(Existing))
        {
            return Existing;
        }
    }

    UWorld *World = GetWorld();
    UCarlaEpisode *Episode = World ? UCarlaStatics::GetCurrentEpisode(World) : nullptr;
    if (World == nullptr || Episode == nullptr)
    {
        return nullptr;
    }

    FActorSpawnParameters SpawnParams;
    SpawnParams.SpawnCollisionHandlingOverride =
        ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
    ATrafficLightBase *Sentinel = World->SpawnActor<ATrafficLightBase>(
        ATrafficLightBase::StaticClass(),
        FTransform(FRotator::ZeroRotator, FVector(0.0, 0.0, -50000.0)),
        SpawnParams);
    if (!IsValid(Sentinel))
    {
        return nullptr;
    }

    Sentinel->SetActorHiddenInGame(true);
    Sentinel->SetActorEnableCollision(false);
    Sentinel->SetTrafficSignState(ETrafficSignState::StopSign);
    Sentinel->SetTrafficLightState(ETrafficLightState::Red);
    Sentinel->Tags.Add(FName(TEXT("CarlaStopSignSentinel")));

    // Register a dormant TrafficSign entry and bind the actor to it. The patched
    // FActorRegistry::Register() binds an actor of another kind to a dormant
    // entry and keeps the entry's type and state:
    //  - WorldObserver::FWorldObserver_GetActorState resolves Registry.FindCarlaActor(Sentinel)
    //    so vehicle_data.has_traffic_light == true while held at the stop line, engaging
    //    TrafficLightStage braking 14 m upstream instead of waiting for JUNCTION_LOOK_AHEAD (5 m).
    //  - The type id traffic.stop keeps it out of world.get_actors().filter("traffic.traffic_light*").
    //    The TrafficSign entry keeps it out of the traffic-light timings that the recorder and
    //    secondary servers read, since the helper has no traffic-light controller.
    //  - DORMANT_ID_COUNTER preserves sequential spawn IDs for client-spawned actors.
    FActorDescription Desc;
    Desc.Id = TEXT("traffic.stop");
    Desc.UId = 0u;
    TSet<crp::CityObjectLabel> Tags;
    Tags.Add(crp::CityObjectLabel::TrafficSigns);
    const FBoundingBox Box{FVector::ZeroVector, FVector(30.0f, 30.0f, 30.0f), FRotator::ZeroRotator};

    FCarlaActor *DormantView = Episode->GetActorRegistry().RegisterDormant(
        Desc, FCarlaActor::ActorType::TrafficSign, Tags, Box, World);
    if (DormantView != nullptr)
    {
        SentinelDormantActorId = DormantView->GetActorId();
        Episode->GetActorRegistry().Register(*Sentinel, Desc, SentinelDormantActorId);
        // Look the entry up again: Register() may replace an entry, which frees DormantView.
        FCarlaActor *View = Episode->GetActorRegistry().FindCarlaActor(SentinelDormantActorId);
        if (FActorData *Data = View != nullptr ? View->GetActorData() : nullptr)
        {
            Data->Location = FDVector(FVector(0.0, 0.0, -50000.0));
            Data->Rotation = FQuat::Identity;
            Data->Scale = FVector::OneVector;
        }
    }

    SentinelTrafficLight = Sentinel;
    return Sentinel;
}

void UCarlaStopSignSubsystem::EnsureMapTopologyCached()
{
    if (bTopologyCached)
    {
        return;
    }
    UWorld *World = GetWorld();
    ACarlaGameModeBase *GameMode = World ? UCarlaStatics::GetGameMode(World) : nullptr;
    if (GameMode == nullptr)
    {
        return;
    }
    const std::optional<carla::road::Map> &OptMap = GameMode->GetMap();
    if (!OptMap.has_value())
    {
        return;
    }

    const carla::road::Map &Map = *OptMap;
    ALargeMapManager *LargeMap = UCarlaStatics::GetLargeMapManager(World);
    const auto Topology = Map.GenerateTopology();

    TMap<int32, TPair<FVector, int32>> JunctionAccum;
    for (const auto &Edge : Topology)
    {
        const auto &EntryWp = Edge.first;
        const auto &InsideWp = Edge.second;
        if (Map.IsJunction(EntryWp.road_id) || !Map.IsJunction(InsideWp.road_id))
        {
            continue;
        }
        FTransform InsideTf = Map.ComputeTransform(InsideWp);
        if (LargeMap != nullptr)
        {
            InsideTf = LargeMap->GlobalToLocalTransform(InsideTf);
        }
        const int32 JId = static_cast<int32>(Map.GetJunctionId(InsideWp.road_id));
        TPair<FVector, int32> &Acc = JunctionAccum.FindOrAdd(JId, TPair<FVector, int32>(FVector::ZeroVector, 0));
        Acc.Key += InsideTf.GetLocation();
        Acc.Value += 1;
    }

    TSet<uint64> SeenRoadLane;
    for (const auto &Edge : Topology)
    {
        const auto &EntryWp = Edge.first;
        const auto &InsideWp = Edge.second;
        if (Map.IsJunction(EntryWp.road_id) || !Map.IsJunction(InsideWp.road_id))
        {
            continue;
        }
        const uint64 Key = (static_cast<uint64>(static_cast<uint32>(EntryWp.road_id)) << 32) |
                           static_cast<uint32>(EntryWp.lane_id);
        if (SeenRoadLane.Contains(Key))
        {
            continue;
        }
        SeenRoadLane.Add(Key);

        FTransform EntryTf = Map.ComputeTransform(EntryWp);
        if (LargeMap != nullptr)
        {
            EntryTf = LargeMap->GlobalToLocalTransform(EntryTf);
        }
        FVector Dir = EntryTf.GetRotation().GetForwardVector();
        Dir.Z = 0.0;
        if (!Dir.Normalize())
        {
            continue;
        }

        const int32 JId = static_cast<int32>(Map.GetJunctionId(InsideWp.road_id));
        FVector JCenter = EntryTf.GetLocation() + Dir * 800.0;
        if (const TPair<FVector, int32> *Acc = JunctionAccum.Find(JId))
        {
            if (Acc->Value > 0)
            {
                JCenter = Acc->Key / static_cast<double>(Acc->Value);
            }
        }

        const float HalfWidthCm = FMath::Clamp(
            static_cast<float>(Map.GetLaneWidth(EntryWp) * 50.0), 120.0f, 300.0f);

        // Place virtual stop line 2.0 m upstream of the junction entry point.
        TopologyApproaches.Add(FTopologyApproach{
            EntryTf.GetLocation() - Dir * 200.0,
            Dir,
            JCenter,
            HalfWidthCm,
            JId,
            static_cast<int32>(EntryWp.road_id),
            static_cast<int32>(EntryWp.lane_id)});
    }

    bTopologyCached = true;
}

void UCarlaStopSignSubsystem::RefreshOpenDriveStopSigns()
{
    UWorld *World = GetWorld();
    if (World == nullptr)
    {
        return;
    }

    for (TActorIterator<ATrafficSignBase> It(World); It; ++It)
    {
        ATrafficSignBase *Sign = *It;
        if (!IsValid(Sign))
        {
            continue;
        }
        UStopSignComponent *StopComp = Sign->FindComponentByClass<UStopSignComponent>();
        const bool bIsStop = (Sign->GetTrafficSignState() == ETrafficSignState::StopSign) ||
                             (StopComp != nullptr);
        if (!bIsStop)
        {
            continue;
        }

        const FObjectKey SignKey(Sign);
        if (ProcessedStopSignActors.Contains(SignKey))
        {
            continue;
        }

        int32 AddedBoxes = 0;
        const int32 GroupId = NextApproachGroupId++;

        if (StopComp != nullptr)
        {
            const TArray<UBoxComponent *> Boxes = StopComp->GetEffectTriggerVolume();
            for (UBoxComponent *Box : Boxes)
            {
                if (!IsValid(Box))
                {
                    continue;
                }
                const FObjectKey BoxKey(Box);
                if (ProcessedStopBoxes.Contains(BoxKey))
                {
                    continue;
                }
                ProcessedStopBoxes.Add(BoxKey);

                FVector Dir = Box->GetForwardVector();
                Dir.Z = 0.0;
                if (!Dir.Normalize())
                {
                    continue;
                }

                // UStopSignComponent places Box center 3.0 m upstream of the signal s-position.
                const FVector OrigLoc = Box->GetComponentLocation();
                const FVector StopLinePos = OrigLoc + Dir * 200.0;

                // Widen and lengthen trigger volume to 11 m upstream so native overlap
                // also registers fast-approaching vehicles well before the junction.
                Box->SetWorldLocation(StopLinePos - Dir * 550.0);
                Box->SetBoxExtent(FVector(550.0f, 180.0f, 160.0f), true);

                FVector JCenter = StopLinePos + Dir * 900.0;
                int32 MatchedJId = -1;
                double BestDistSq = FMath::Square(1800.0);
                for (const FTopologyApproach &Topo : TopologyApproaches)
                {
                    if ((Topo.Dir2D | Dir) < 0.75)
                    {
                        continue;
                    }
                    const double D2 = FVector::DistSquared2D(Topo.StopPos, StopLinePos);
                    if (D2 < BestDistSq)
                    {
                        BestDistSq = D2;
                        JCenter = Topo.JunctionCenter;
                        MatchedJId = Topo.JunctionId;
                    }
                }

                StopApproaches.Add(FStopApproach{
                    GroupId,
                    StopLinePos,
                    Dir,
                    JCenter,
                    190.0f,
                    MatchedJId});
                ++AddedBoxes;
            }
        }

        if (AddedBoxes > 0 || StopComp == nullptr)
        {
            ProcessedStopSignActors.Add(SignKey);
        }
    }
}

void UCarlaStopSignSubsystem::ScanStreamedStopSignProps()
{
    UWorld *World = GetWorld();
    if (World == nullptr || !bTopologyCached || TopologyApproaches.IsEmpty())
    {
        return;
    }

    TArray<FVector> NewPropPositions;

    for (TObjectIterator<UFastGeoContainer> It; It; ++It)
    {
        UFastGeoContainer *Container = *It;
        if (Container == nullptr || Container->GetWorld() != World || !Container->IsRegistered())
        {
            continue;
        }
        const FObjectKey ContainerKey(Container);
        if (ScannedFastGeoContainers.Contains(ContainerKey))
        {
            continue;
        }
        ScannedFastGeoContainers.Add(ContainerKey);

        for (IPrimitiveComponent *PrimIface : Container->GetPrimitiveComponents())
        {
            if (PrimIface == nullptr)
            {
                continue;
            }
            FFastGeoPrimitiveComponent *Prim =
                static_cast<FFastGeoPrimitiveComponent *>(PrimIface);
            FFastGeoStaticMeshComponentBase *MeshComp =
                Prim->CastTo<FFastGeoStaticMeshComponentBase>();
            if (MeshComp == nullptr || !IsStopSignMeshAsset(MeshComp->GetStaticMesh()))
            {
                continue;
            }

            const FTransform CompWorld = Prim->GetTransform();
            if (FFastGeoInstancedStaticMeshComponent *ISM =
                    Prim->CastTo<FFastGeoInstancedStaticMeshComponent>())
            {
                ISM->ForEachInstanceMatrix(
                    [&CompWorld, &NewPropPositions](const FMatrix &LocalMatrix)
                    {
                        const FTransform WorldTf = FTransform(LocalMatrix) * CompWorld;
                        NewPropPositions.Add(WorldTf.GetLocation());
                    });
            }
            else
            {
                NewPropPositions.Add(CompWorld.GetLocation());
            }
        }
    }

    for (TActorIterator<AActor> It(World); It; ++It)
    {
        AActor *Actor = *It;
        if (!IsValid(Actor) || Actor->IsA<ATrafficSignBase>())
        {
            continue;
        }
        const FObjectKey ActorKey(Actor);
        if (ScannedStaticMeshActors.Contains(ActorKey))
        {
            continue;
        }
        ScannedStaticMeshActors.Add(ActorKey);

        TInlineComponentArray<UStaticMeshComponent *> MeshComps(Actor);
        for (UStaticMeshComponent *Comp : MeshComps)
        {
            if (!IsValid(Comp) || !IsStopSignMeshAsset(Comp->GetStaticMesh()))
            {
                continue;
            }
            if (UInstancedStaticMeshComponent *ISM = Cast<UInstancedStaticMeshComponent>(Comp))
            {
                const int32 Count = ISM->GetInstanceCount();
                for (int32 Idx = 0; Idx < Count; ++Idx)
                {
                    FTransform InstWorld;
                    if (ISM->GetInstanceTransform(Idx, InstWorld, true))
                    {
                        NewPropPositions.Add(InstWorld.GetLocation());
                    }
                }
            }
            else
            {
                NewPropPositions.Add(Comp->GetComponentLocation());
            }
        }
    }

    if (NewPropPositions.IsEmpty())
    {
        return;
    }

    // Collect signalised approach stop-line locations so we do not add stop-sign
    // holds onto approaches already governed by a live traffic light.
    TArray<TPair<FVector, FVector>> SignalisedApproaches;
    for (TActorIterator<ATrafficLightBase> It(World); It; ++It)
    {
        ATrafficLightBase *Light = *It;
        if (!IsValid(Light) || Light == SentinelTrafficLight.Get())
        {
            continue;
        }
        UTrafficLightComponent *TLComp = Light->GetTrafficLightComponent();
        if (TLComp == nullptr)
        {
            continue;
        }
        for (UBoxComponent *Box : TLComp->GetEffectTriggerVolume())
        {
            if (IsValid(Box))
            {
                FVector Dir = Box->GetForwardVector();
                Dir.Z = 0.0;
                if (Dir.Normalize())
                {
                    SignalisedApproaches.Emplace(Box->GetComponentLocation(), Dir);
                }
            }
        }
    }

    UCarlaEpisode *Episode = UCarlaStatics::GetCurrentEpisode(World);
    int32 NewlyBoundProps = 0;

    for (const FVector &PropPos : NewPropPositions)
    {
        bool bDuplicateProp = false;
        for (const FVector &Known : DiscoveredPropLocations)
        {
            if (FVector::DistSquared2D(Known, PropPos) < FMath::Square(250.0))
            {
                bDuplicateProp = true;
                break;
            }
        }
        if (bDuplicateProp)
        {
            continue;
        }
        DiscoveredPropLocations.Add(PropPos);

        // Find the nearest junction approach whose right-hand kerb passes beside PropPos.
        const FTopologyApproach *BestAnchor = nullptr;
        double BestScore = TNumericLimits<double>::Max();
        for (const FTopologyApproach &Topo : TopologyApproaches)
        {
            const FVector Right2D(-Topo.Dir2D.Y, Topo.Dir2D.X, 0.0);
            const FVector Rel = PropPos - Topo.StopPos;
            const double Along = (Rel.X * Topo.Dir2D.X + Rel.Y * Topo.Dir2D.Y);
            const double Lateral = (Rel.X * Right2D.X + Rel.Y * Right2D.Y);
            if (FMath::Abs(Along) > 1800.0 || Lateral < -250.0 || Lateral > 1600.0)
            {
                continue;
            }
            const double Score = FMath::Abs(Along) + FMath::Abs(Lateral - Topo.HalfWidthCm);
            if (Score < BestScore)
            {
                BestScore = Score;
                BestAnchor = &Topo;
            }
        }
        if (BestAnchor == nullptr)
        {
            continue;
        }

        // Skip if a traffic light already governs this approach arm.
        bool bSignalised = false;
        for (const TPair<FVector, FVector> &Sig : SignalisedApproaches)
        {
            if ((Sig.Value | BestAnchor->Dir2D) >= 0.75 &&
                FVector::DistSquared2D(Sig.Key, BestAnchor->StopPos) < FMath::Square(1800.0))
            {
                bSignalised = true;
                break;
            }
        }
        if (bSignalised)
        {
            continue;
        }

        const int32 GroupId = NextApproachGroupId++;
        int32 AddedForProp = 0;

        // Bind all co-directional lanes of the same junction approach arm.
        for (const FTopologyApproach &Topo : TopologyApproaches)
        {
            if (Topo.JunctionId != BestAnchor->JunctionId ||
                (Topo.Dir2D | BestAnchor->Dir2D) < 0.80 ||
                FVector::DistSquared2D(Topo.StopPos, BestAnchor->StopPos) > FMath::Square(1600.0))
            {
                continue;
            }

            bool bAlreadyCovered = false;
            for (const FStopApproach &Existing : StopApproaches)
            {
                if ((Existing.Dir2D | Topo.Dir2D) >= 0.80 &&
                    FVector::DistSquared2D(Existing.StopPos, Topo.StopPos) < FMath::Square(220.0))
                {
                    bAlreadyCovered = true;
                    break;
                }
            }
            if (!bAlreadyCovered)
            {
                StopApproaches.Add(FStopApproach{
                    GroupId,
                    Topo.StopPos,
                    Topo.Dir2D,
                    Topo.JunctionCenter,
                    Topo.HalfWidthCm,
                    Topo.JunctionId});
                ++AddedForProp;
            }
        }

        // Ensure world.get_actors().filter("traffic.stop*") includes a stop sign actor near PropPos.
        bool bHasStopActorNear = false;
        for (TActorIterator<ATrafficSignBase> SignIt(World); SignIt; ++SignIt)
        {
            ATrafficSignBase *ExistingSign = *SignIt;
            if (IsValid(ExistingSign) &&
                ExistingSign->GetTrafficSignState() == ETrafficSignState::StopSign &&
                FVector::DistSquared2D(ExistingSign->GetActorLocation(), PropPos) < FMath::Square(1500.0))
            {
                bHasStopActorNear = true;
                break;
            }
        }
        if (!bHasStopActorNear && Episode != nullptr)
        {
            FActorSpawnParameters SpawnParams;
            SpawnParams.SpawnCollisionHandlingOverride =
                ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
            const FRotator SignRot = (-BestAnchor->Dir2D).Rotation();
            if (ATrafficSignBase *NewSign = World->SpawnActor<ATrafficSignBase>(
                    ATrafficSignBase::StaticClass(),
                    FTransform(SignRot, PropPos),
                    SpawnParams))
            {
                NewSign->SetTrafficSignState(ETrafficSignState::StopSign);
                NewSign->SetActorHiddenInGame(true);
                NewSign->SetActorEnableCollision(false);
                FActorDescription Desc;
                Desc.Id = TEXT("traffic.stop");
                Desc.UId = 0u;
                Episode->GetActorRegistry().Register(*NewSign, Desc);
                ProcessedStopSignActors.Add(FObjectKey(NewSign));
                SpawnedPropStopSignKeys.Add(FObjectKey(NewSign));
                SpawnedPropStopSigns.Add(NewSign);
            }
        }

        if (AddedForProp > 0)
        {
            ++NewlyBoundProps;
        }
    }

    if (NewlyBoundProps > 0)
    {
        UE_LOG(LogCarlaCitySample, Log,
               TEXT("CarlaStopSign: bound %d streamed SM_StopSign_A prop(s) (%d total stop lane approaches)"),
               NewlyBoundProps, StopApproaches.Num());
    }
}

bool UCarlaStopSignSubsystem::IsJunctionClearForVehicle(
    const ACarlaWheeledVehicle *EgoVehicle,
    const FStopApproach &Approach) const
{
    UWorld *World = GetWorld();
    const UCarlaEpisode *Episode = World ? UCarlaStatics::GetCurrentEpisode(World) : nullptr;
    if (Episode == nullptr)
    {
        return true;
    }

    constexpr double kConflictRadiusSq = 1500.0 * 1500.0;
    for (const auto &Pair : Episode->GetActorRegistry())
    {
        const FCarlaActor *Other = Pair.Value.Get();
        if (Other == nullptr || Other->GetActorType() != FCarlaActor::ActorType::Vehicle)
        {
            continue;
        }
        if (!Other->IsDormant() && Other->GetActor() == EgoVehicle)
        {
            continue;
        }

        FVector OtherPos = FVector::ZeroVector;
        FVector OtherVel = FVector::ZeroVector;
        if (Other->IsDormant())
        {
            if (const FActorData *Data = Other->GetActorData())
            {
                OtherPos = Data->Location.ToFVector();
                OtherVel = Data->Velocity;
            }
        }
        else if (const AActor *OtherActor = Other->GetActor())
        {
            OtherPos = OtherActor->GetActorLocation();
            OtherVel = OtherActor->GetVelocity();
        }

        if (OtherVel.SizeSquared2D() < FMath::Square(120.0))
        {
            continue;
        }

        FVector OtherDir = OtherVel;
        OtherDir.Z = 0.0;
        if (!OtherDir.Normalize())
        {
            continue;
        }

        // Co-directional traffic on the same approach does not conflict.
        if ((OtherDir | Approach.Dir2D) > 0.78)
        {
            continue;
        }

        const double DistSq = FVector::DistSquared2D(OtherPos, Approach.JunctionCenter);
        const FVector FuturePos = OtherPos + OtherVel * 1.0;
        const double FutureDistSq = FVector::DistSquared2D(FuturePos, Approach.JunctionCenter);
        if (DistSq < kConflictRadiusSq || (FutureDistSq < kConflictRadiusSq && FutureDistSq < DistSq))
        {
            return false;
        }
    }

    return true;
}

void UCarlaStopSignSubsystem::ApplyDuplicateStopSignVisibility(int32 HideMode)
{
    UWorld *World = GetWorld();
    if (World == nullptr)
    {
        return;
    }

    const ATrafficLightBase *Sentinel = SentinelTrafficLight.Get();
    int32 HidCount = 0;
    int32 RestoredCount = 0;

    for (TActorIterator<ATrafficSignBase> It(World); It; ++It)
    {
        ATrafficSignBase *Sign = *It;
        if (!IsValid(Sign) || Sign == Sentinel)
        {
            continue;
        }
        const FObjectKey SignKey(Sign);
        if (SpawnedPropStopSignKeys.Contains(SignKey))
        {
            continue;
        }
        const UStopSignComponent *StopComp = Sign->FindComponentByClass<UStopSignComponent>();
        const bool bIsOpenDriveStop =
            (StopComp != nullptr) ||
            (Cast<ATrafficLightManager>(Sign->GetOwner()) != nullptr &&
             Sign->GetTrafficSignState() == ETrafficSignState::StopSign);
        if (!bIsOpenDriveStop)
        {
            continue;
        }

        bool bShouldHide = false;
        if (HideMode == 1)
        {
            bShouldHide = true;
        }
        else if (HideMode == 2)
        {
            bShouldHide = HasNearbyNativeStopProp(Sign->GetActorLocation(), DiscoveredPropLocations);
        }

        if (const bool *PrevHidden = AppliedStopSignHiddenState.Find(SignKey))
        {
            if (*PrevHidden == bShouldHide)
            {
                continue;
            }
        }
        else if (!bShouldHide)
        {
            AppliedStopSignHiddenState.Add(SignKey, false);
            continue;
        }

        AppliedStopSignHiddenState.Add(SignKey, bShouldHide);
        Sign->SetActorHiddenInGame(bShouldHide);

        TArray<UPrimitiveComponent *> Primitives;
        Sign->GetComponents(Primitives);
        for (UPrimitiveComponent *Prim : Primitives)
        {
            if (!IsValid(Prim) || Prim->IsA<UBoxComponent>())
            {
                continue;
            }
            const FObjectKey PrimKey(Prim);
            if (!OriginalStopSignMeshCollision.Contains(PrimKey))
            {
                OriginalStopSignMeshCollision.Add(PrimKey, Prim->GetCollisionEnabled());
            }
            Prim->SetHiddenInGame(bShouldHide, false);
            const ECollisionEnabled::Type RestoreCollision =
                OriginalStopSignMeshCollision.FindRef(PrimKey);
            Prim->SetCollisionEnabled(
                bShouldHide ? ECollisionEnabled::NoCollision : RestoreCollision);
        }

        if (bShouldHide)
        {
            ++HidCount;
        }
        else
        {
            ++RestoredCount;
        }
    }

    AppliedHideStopSignMode = HideMode;
    if (HidCount > 0)
    {
        UE_LOG(LogCarlaCitySample, Log,
               TEXT("CarlaStopSign: hid %d OpenDRIVE STOP sign mesh(es) (mode=%d, traffic.stop actors and trigger boxes kept)"),
               HidCount, HideMode);
    }
    if (RestoredCount > 0)
    {
        UE_LOG(LogCarlaCitySample, Log,
               TEXT("CarlaStopSign: restored %d OpenDRIVE STOP sign mesh(es) (mode=%d)"),
               RestoredCount, HideMode);
    }
}

void UCarlaStopSignSubsystem::Tick(float DeltaTime)
{
    UWorld *World = GetWorld();
    if (World == nullptr)
    {
        return;
    }

    const double Now = World->GetTimeSeconds();
    const int32 HideMode = FMath::Clamp(CVarCarlaHideDuplicateStopSigns.GetValueOnGameThread(), 0, 2);
    if (HideMode != AppliedHideStopSignMode || Now - LastVisibilityScanTime >= 0.5)
    {
        LastVisibilityScanTime = Now;
        ApplyDuplicateStopSignVisibility(HideMode);
    }

    if (CVarCarlaEnforceStopSigns.GetValueOnGameThread() == 0)
    {
        if (!VehicleTrackers.IsEmpty())
        {
            ReleaseAllHeldVehicles();
            VehicleTrackers.Reset();
        }
        return;
    }

    if (Now - LastDiscoveryScanTime >= 0.5)
    {
        LastDiscoveryScanTime = Now;
        EnsureMapTopologyCached();
        RefreshOpenDriveStopSigns();
        ScanStreamedStopSignProps();
    }

    if (StopApproaches.IsEmpty())
    {
        return;
    }

    ATrafficLightBase *Sentinel = EnsureSentinelTrafficLight();
    if (Sentinel == nullptr)
    {
        return;
    }

    TSet<FObjectKey> LiveVehicles;
    for (TActorIterator<ACarlaWheeledVehicle> It(World); It; ++It)
    {
        ACarlaWheeledVehicle *Vehicle = *It;
        if (!IsValid(Vehicle))
        {
            continue;
        }
        AWheeledVehicleAIController *Controller =
            Cast<AWheeledVehicleAIController>(Vehicle->GetController());
        if (Controller == nullptr)
        {
            continue;
        }

        const FObjectKey VehKey(Vehicle);
        LiveVehicles.Add(VehKey);
        FVehicleStopTracker &Tracker = VehicleTrackers.FindOrAdd(VehKey);

        const FVector Pos = Vehicle->GetActorLocation();
        FVector Fwd = Vehicle->GetActorForwardVector();
        Fwd.Z = 0.0;
        if (!Fwd.Normalize())
        {
            continue;
        }

        // Reset completed-approach Latch once the vehicle has driven past the stop line.
        if (Tracker.CompletedGroupId != -1 &&
            FVector::DistSquared2D(Pos, Tracker.CompletedStopPos) > FMath::Square(1600.0))
        {
            Tracker.CompletedGroupId = -1;
        }

        // Find the closest matching stop-controlled approach ahead of (or right at) the vehicle.
        const FStopApproach *Matched = nullptr;
        double BestAlong = TNumericLimits<double>::Max();
        for (const FStopApproach &App : StopApproaches)
        {
            if ((Fwd | App.Dir2D) < 0.65)
            {
                continue;
            }
            const FVector Right2D(-App.Dir2D.Y, App.Dir2D.X, 0.0);
            const FVector ToStop = App.StopPos - Pos;
            const double DistToStopCm = ToStop.X * App.Dir2D.X + ToStop.Y * App.Dir2D.Y;
            const double LateralCm = FMath::Abs(ToStop.X * Right2D.X + ToStop.Y * Right2D.Y);
            if (LateralCm > FMath::Max(230.0f, App.HalfWidthCm + 75.0f))
            {
                continue;
            }
            // Active approach window: 14 m upstream of the stop line to 2.0 m past it.
            if (DistToStopCm < -200.0 || DistToStopCm > 1400.0)
            {
                continue;
            }
            if (DistToStopCm < BestAlong)
            {
                BestAlong = DistToStopCm;
                Matched = &App;
            }
        }

        ATrafficLightBase *CurrentLight = Controller->GetTrafficLight();
        const bool bAtRealTrafficLight = (CurrentLight != nullptr && CurrentLight != Sentinel);
        if (bAtRealTrafficLight)
        {
            continue;
        }

        if (Matched == nullptr || Tracker.CompletedGroupId == Matched->GroupId)
        {
            if (CurrentLight == Sentinel)
            {
                Controller->SetTrafficLight(nullptr);
                Controller->SetTrafficLightState(ETrafficLightState::Green);
            }
            Tracker.ActiveGroupId = -1;
            Tracker.StoppedSeconds = 0.0f;
            Tracker.HoldElapsedSeconds = 0.0f;
            continue;
        }

        if (Tracker.ActiveGroupId != Matched->GroupId)
        {
            Tracker.ActiveGroupId = Matched->GroupId;
            Tracker.StoppedSeconds = 0.0f;
            Tracker.HoldElapsedSeconds = 0.0f;
        }

        Tracker.HoldElapsedSeconds += DeltaTime;
        const float SpeedCmS = static_cast<float>(Vehicle->GetVelocity().Size2D());

        // Accumulate stopped dwell time once the vehicle is near the stop line (<= 9.5 m)
        // and nearly stationary (<= 30 cm/s = 1.08 km/h), or after 5 s if queued behind a lead car.
        if (SpeedCmS <= 30.0f && (BestAlong <= 950.0 || Tracker.HoldElapsedSeconds >= 5.0f))
        {
            Tracker.StoppedSeconds += DeltaTime;
        }

        const bool bStopSatisfied = (Tracker.StoppedSeconds >= 0.6f);
        const bool bClearOrTimedOut =
            bStopSatisfied &&
            (Tracker.HoldElapsedSeconds >= 8.0f || IsJunctionClearForVehicle(Vehicle, *Matched));

        if (bClearOrTimedOut)
        {
            Tracker.CompletedGroupId = Matched->GroupId;
            Tracker.CompletedStopPos = Matched->StopPos;
            Tracker.ActiveGroupId = -1;
            Tracker.StoppedSeconds = 0.0f;
            Tracker.HoldElapsedSeconds = 0.0f;
            if (CurrentLight == Sentinel)
            {
                Controller->SetTrafficLight(nullptr);
            }
            Controller->SetTrafficLightState(ETrafficLightState::Green);
        }
        else
        {
            Controller->SetTrafficLight(Sentinel);
            Controller->SetTrafficLightState(ETrafficLightState::Red);
        }
    }

    for (auto MapIt = VehicleTrackers.CreateIterator(); MapIt; ++MapIt)
    {
        if (!LiveVehicles.Contains(MapIt.Key()))
        {
            MapIt.RemoveCurrent();
        }
    }
}
