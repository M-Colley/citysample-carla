// Copyright (c) 2026 City Sample -> CARLA.
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#include "CarlaParkedVehiclesAndStreamingSubsystem.h"

#include "CarlaCitySampleLog.h"
#include "CarlaFastGeoTagger.h"

#include "Carla/Actor/ActorInfo.h"
#include "Carla/Actor/ActorRegistry.h"
#include "Carla/Actor/CarlaActor.h"
#include "Carla/Game/CarlaEpisode.h"
#include "Carla/Game/CarlaGameModeBase.h"
#include "Carla/Game/CarlaStatics.h"
#include "Carla/Util/BoundingBox.h"
#include "Carla/Util/EnvironmentObject.h"
#include "Carla/Util/ObjectRegister.h"
#include "Carla/Util/CarlaStreamingWait.h"
#include "Carla/Util/RayTracer.h"

#include "Components/WorldPartitionStreamingSourceComponent.h"
#include "Engine/StaticMesh.h"
#include "Engine/World.h"
#include "HAL/IConsoleManager.h"
#include "Hash/CityHash.h"
#include "UObject/UnrealType.h"
#include "WorldPartition/WorldPartition.h"
#include "WorldPartition/WorldPartitionRuntimeCell.h"
#include "WorldPartition/WorldPartitionSubsystem.h"

#include "Mass/EntityFragments.h"
#include "MassCommonFragments.h"
#include "MassEntityManager.h"
#include "MassExecutionContext.h"
#include "MassRepresentationFragments.h"
#include "MassRepresentationSubsystem.h"
#include "MassRepresentationTypes.h"
#include "MassTrafficFragments.h"

namespace
{
  namespace crp = carla::rpc;

  static TAutoConsoleVariable<int32> CVarCarlaExposeParkedVehicles(
      TEXT("carla.MassBridge.ExposeParkedVehicles"),
      1,
      TEXT("Publish all MassTraffic parked vehicles across the map into CARLA's "
           "UObjectRegister so world.get_environment_objects(CityObjectLabel.Car) "
           "returns every Epic parked car regardless of camera distance.\n"
           "  0: off\n"
           "  1: on (default)"),
      ECVF_Default);

  static TAutoConsoleVariable<int32> CVarCarlaRayAutoStream(
      TEXT("carla.Streaming.RayAutoStream"),
      1,
      TEXT("Stream the World Partition cells along each world.cast_ray() and ground_projection() "
           "segment, and wait until they are active, before tracing. Without it a ray outside the "
           "streamed area passes through unloaded space.\n"
           "  1: stream along rays (default)\n"
           "  0: trace only what is streamed"),
      ECVF_Default);

  static TAutoConsoleVariable<float> CVarCarlaRayStreamRadiusCm(
      TEXT("carla.Streaming.RayStreamRadiusCm"),
      6400.0f,
      TEXT("Radius of the streaming circles placed along a ray, one every radius (default 6400 cm)."),
      ECVF_Default);

  static TAutoConsoleVariable<float> CVarCarlaRayStreamWaitSeconds(
      TEXT("carla.Streaming.RayStreamWaitSeconds"),
      4.0f,
      TEXT("Time budget (s) for activating the cells along a ray before it is traced (default 4). "
           "Keep it below the client's RPC timeout."),
      ECVF_Default);

  static TAutoConsoleVariable<float> CVarCarlaRayStreamKeepSeconds(
      TEXT("carla.Streaming.RayStreamKeepSeconds"),
      30.0f,
      TEXT("Seconds the cells streamed for a ray stay loaded (default 30), so repeated rays over "
           "the same area do not wait again."),
      ECVF_Default);

  static TAutoConsoleVariable<float> CVarCarlaStreamingAnchorRadiusCm(
      TEXT("carla.Streaming.DefaultAnchorRadiusCm"),
      25000.0f,
      TEXT("Default World Partition loading radius (in Unreal cm) attached to CARLA "
           "actors spawned with role_name=\"streaming_anchor\" (25000 cm = 250 m)."),
      ECVF_Default);

  constexpr TCHAR kParkedEnvPrefix[] = TEXT("MassParkedVehicle_");

  bool ParseStreamingAnchorRole(const FString &RoleValue, float &OutCustomRadiusCm)
  {
    OutCustomRadiusCm = -1.0f;
    FString Trimmed = RoleValue;
    Trimmed.TrimStartAndEndInline();
    if (!Trimmed.StartsWith(TEXT("streaming_anchor"), ESearchCase::IgnoreCase) &&
        !Trimmed.StartsWith(TEXT("stream_pin"), ESearchCase::IgnoreCase))
    {
      return false;
    }
    int32 ColonIdx = INDEX_NONE;
    if (Trimmed.FindChar(TEXT(':'), ColonIdx))
    {
      const FString NumPart = Trimmed.Mid(ColonIdx + 1);
      const float ParsedMeters = FCString::Atof(*NumPart);
      if (ParsedMeters > 5.0f)
      {
        OutCustomRadiusCm = FMath::Clamp(ParsedMeters * 100.0f, 1000.0f, 150000.0f);
      }
    }
    return true;
  }

  TArray<FEnvironmentObject> *AccessMutableEnvironmentObjects(ACarlaGameModeBase *GameMode)
  {
    if (GameMode == nullptr)
    {
      return nullptr;
    }
    static FObjectProperty *ObjRegProp = FindFProperty<FObjectProperty>(
        ACarlaGameModeBase::StaticClass(), TEXT("ObjectRegister"));
    static FArrayProperty *EnvArrProp = FindFProperty<FArrayProperty>(
        UObjectRegister::StaticClass(), TEXT("EnvironmentObjects"));
    if (ObjRegProp == nullptr || EnvArrProp == nullptr)
    {
      return nullptr;
    }
    UObject *RegObj = ObjRegProp->GetObjectPropertyValue_InContainer(GameMode);
    UObjectRegister *ObjectRegister = Cast<UObjectRegister>(RegObj);
    if (ObjectRegister == nullptr)
    {
      return nullptr;
    }
    return EnvArrProp->ContainerPtrToValuePtr<TArray<FEnvironmentObject>>(ObjectRegister);
  }
}

void UCarlaParkedVehiclesAndStreamingSubsystem::Initialize(FSubsystemCollectionBase &Collection)
{
    Super::Initialize(Collection);

    if (!IsTemplate())
    {
        const UWorld *MyWorld = GetWorld();
        if (MyWorld != nullptr &&
            (MyWorld->WorldType == EWorldType::Game || MyWorld->WorldType == EWorldType::PIE))
        {
            CmdPin = IConsoleManager::Get().RegisterConsoleCommand(
                TEXT("carla.Streaming.Pin"),
                TEXT("carla.Streaming.Pin <X_cm> <Y_cm> <Z_cm> [Radius_cm] : Pin World Partition "
                     "streaming around a remote location without moving hero or spectator."),
                FConsoleCommandWithArgsDelegate::CreateWeakLambda(
                    this,
                    [this](const TArray<FString> &Args)
                    {
                        if (Args.Num() < 3)
                        {
                            UE_LOG(LogCarlaCitySample, Warning,
                                   TEXT("Usage: carla.Streaming.Pin <X_cm> <Y_cm> <Z_cm> [Radius_cm]"));
                            return;
                        }
                        const FVector Loc(
                            FCString::Atod(*Args[0]),
                            FCString::Atod(*Args[1]),
                            FCString::Atod(*Args[2]));
                        const float RadiusCm =
                            (Args.Num() >= 4)
                                ? FMath::Clamp(FCString::Atof(*Args[3]), 1000.0f, 150000.0f)
                                : CVarCarlaStreamingAnchorRadiusCm.GetValueOnGameThread();
                        AddConsoleStreamingPin(Loc, RadiusCm);
                    }),
                ECVF_Default);

            CmdClearPins = IConsoleManager::Get().RegisterConsoleCommand(
                TEXT("carla.Streaming.ClearPins"),
                TEXT("Remove all streaming pins created via carla.Streaming.Pin."),
                FConsoleCommandDelegate::CreateWeakLambda(
                    this,
                    [this]()
                    {
                        ClearConsoleStreamingPins();
                    }),
                ECVF_Default);

            URayTracer::SetPreTraceHook(
                [WeakThis = TWeakObjectPtr<UCarlaParkedVehiclesAndStreamingSubsystem>(this)](
                    UWorld *TraceWorld, const FVector &Start, const FVector &End)
                {
                    UCarlaParkedVehiclesAndStreamingSubsystem *Self = WeakThis.Get();
                    if (Self != nullptr && Self->GetWorld() == TraceWorld)
                    {
                        Self->StreamAlongSegment(TraceWorld, Start, End);
                    }
                });
            bRayHookInstalled = true;
        }
    }
}

void UCarlaParkedVehiclesAndStreamingSubsystem::Deinitialize()
{
    if (CmdPin != nullptr)
    {
        IConsoleManager::Get().UnregisterConsoleObject(CmdPin);
        CmdPin = nullptr;
    }
    if (CmdClearPins != nullptr)
    {
        IConsoleManager::Get().UnregisterConsoleObject(CmdClearPins);
        CmdClearPins = nullptr;
    }

    ClearConsoleStreamingPins();
    if (bRayHookInstalled)
    {
        URayTracer::SetPreTraceHook(nullptr);
        bRayHookInstalled = false;
    }
    for (const FRayPin &Pin : RayPins)
    {
        if (AActor *PinActor = Pin.Actor.Get())
        {
            PinActor->Destroy();
        }
    }
    RayPins.Reset();
    AttachedAnchorComponents.Reset();
    ParkedMeshShapeCache.Reset();
    LastPublishedParkedCount = -1;
    Super::Deinitialize();
}

bool UCarlaParkedVehiclesAndStreamingSubsystem::IsTickable() const
{
    if (IsTemplate())
    {
        return false;
    }
    const UWorld *World = GetWorld();
    return World != nullptr &&
           (World->WorldType == EWorldType::Game || World->WorldType == EWorldType::PIE);
}

void UCarlaParkedVehiclesAndStreamingSubsystem::AddConsoleStreamingPin(
    const FVector &WorldLocationCm,
    float RadiusCm)
{
    UWorld *World = GetWorld();
    if (World == nullptr)
    {
        return;
    }

    FActorSpawnParameters SpawnParams;
    SpawnParams.SpawnCollisionHandlingOverride =
        ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
    AActor *PinActor = World->SpawnActor<AActor>(
        AActor::StaticClass(),
        FTransform(FRotator::ZeroRotator, WorldLocationCm),
        SpawnParams);
    if (!IsValid(PinActor))
    {
        return;
    }

    USceneComponent *Root = NewObject<USceneComponent>(PinActor, TEXT("PinRoot"));
    PinActor->SetRootComponent(Root);
    Root->SetWorldLocation(WorldLocationCm);
    Root->RegisterComponent();
    PinActor->SetActorHiddenInGame(true);
    PinActor->SetActorEnableCollision(false);

    UWorldPartitionStreamingSourceComponent *StreamComp =
        NewObject<UWorldPartitionStreamingSourceComponent>(PinActor, TEXT("CarlaStreamingPin"));
    FStreamingSourceShape Shape;
    Shape.bUseGridLoadingRange = false;
    Shape.Radius = RadiusCm;
    Shape.bIsSector = false;
    StreamComp->Shapes.Add(Shape);
    StreamComp->Priority = EStreamingSourcePriority::High;
    StreamComp->TargetState = EStreamingSourceTargetState::Activated;
    StreamComp->EnableStreamingSource();
    StreamComp->RegisterComponent();

    ConsolePinActors.Add(PinActor);
    UE_LOG(LogCarlaCitySample, Log,
           TEXT("CarlaStreaming: pinned World Partition source at (%.0f, %.0f, %.0f) cm (radius %.0f cm)"),
           WorldLocationCm.X, WorldLocationCm.Y, WorldLocationCm.Z, RadiusCm);
}

void UCarlaParkedVehiclesAndStreamingSubsystem::StreamAlongSegment(
    UWorld *World,
    const FVector &Start,
    const FVector &End)
{
    if (World == nullptr || CVarCarlaRayAutoStream.GetValueOnGameThread() == 0 ||
        World->GetWorldPartition() == nullptr)
    {
        return;
    }
    UWorldPartitionSubsystem *WP = World->GetSubsystem<UWorldPartitionSubsystem>();
    if (WP == nullptr)
    {
        return;
    }
    const float RadiusCm = FMath::Max(1000.0f, CVarCarlaRayStreamRadiusCm.GetValueOnGameThread());
    const FVector Delta = End - Start;
    // Circles of radius R every R cover a corridor at least 0.87 R wide on each side.
    const int32 Steps = FMath::Clamp(FMath::CeilToInt32(Delta.Size() / RadiusCm), 0, 256);
    TArray<FWorldPartitionStreamingQuerySource> Queries;
    Queries.Reserve(Steps + 1);
    for (int32 Step = 0; Step <= Steps; ++Step)
    {
        FWorldPartitionStreamingQuerySource Query(
            Start + Delta * (Steps > 0 ? double(Step) / double(Steps) : 0.0));
        Query.Radius = RadiusCm;
        Query.bUseGridLoadingRange = false;
        Queries.Add(Query);
    }
    if (WP->IsStreamingCompleted(EWorldPartitionRuntimeCellState::Activated, Queries, false))
    {
        return;
    }

    FActorSpawnParameters SpawnParams;
    SpawnParams.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
    AActor *PinActor = World->SpawnActor<AActor>(AActor::StaticClass(), FTransform(Start), SpawnParams);
    if (!IsValid(PinActor))
    {
        return;
    }
    USceneComponent *Root = NewObject<USceneComponent>(PinActor, TEXT("RayPinRoot"));
    PinActor->SetRootComponent(Root);
    Root->SetWorldLocation(Start);
    Root->RegisterComponent();
    PinActor->SetActorHiddenInGame(true);
    PinActor->SetActorEnableCollision(false);
    UWorldPartitionStreamingSourceComponent *StreamComp =
        NewObject<UWorldPartitionStreamingSourceComponent>(PinActor, TEXT("CarlaRayStreamingPin"));
    for (const FWorldPartitionStreamingQuerySource &Query : Queries)
    {
        FStreamingSourceShape Shape;
        Shape.bUseGridLoadingRange = false;
        Shape.Radius = RadiusCm;
        Shape.bIsSector = false;
        Shape.Location = Query.Location - Start;
        StreamComp->Shapes.Add(Shape);
    }
    StreamComp->Priority = EStreamingSourcePriority::High;
    StreamComp->TargetState = EStreamingSourceTargetState::Activated;
    StreamComp->EnableStreamingSource();
    StreamComp->RegisterComponent();

    const carla_streaming::FStreamingWait Wait = carla_streaming::BlockUntilActivated(
        *World, Queries, FMath::Max(0.0f, CVarCarlaRayStreamWaitSeconds.GetValueOnGameThread()));
    if (UCarlaFastGeoTaggerSubsystem *Tagger = World->GetSubsystem<UCarlaFastGeoTaggerSubsystem>())
    {
        Tagger->TagFastGeoGeometry();
    }
    RayPins.Add(FRayPin{PinActor, World->GetTimeSeconds() +
                                      FMath::Max(0.0f, CVarCarlaRayStreamKeepSeconds.GetValueOnGameThread())});
    ++RayStreamBlocks;
    if (RayStreamBlocks <= 20 || RayStreamBlocks % 100 == 0)
    {
        UE_LOG(LogCarlaCitySample, Log,
               TEXT("CarlaStreaming: streamed %d circles of %.0f m along a %.0f m ray: %s after %d pass(es) "
                    "in %.2f s (visible levels %d -> %d, ray stream %d)"),
               Queries.Num(), RadiusCm / 100.0f, Delta.Size() / 100.0,
               Wait.bCompleted ? TEXT("activated") : TEXT("NOT activated"), Wait.Passes, Wait.Seconds,
               Wait.VisibleBefore, Wait.VisibleAfter, RayStreamBlocks);
    }
}

void UCarlaParkedVehiclesAndStreamingSubsystem::ClearConsoleStreamingPins()
{
    for (const TWeakObjectPtr<AActor> &WeakPin : ConsolePinActors)
    {
        if (AActor *Pin = WeakPin.Get())
        {
            if (IsValid(Pin))
            {
                Pin->Destroy();
            }
        }
    }
    ConsolePinActors.Reset();
}

void UCarlaParkedVehiclesAndStreamingSubsystem::UpdateActorStreamingAnchors()
{
    UWorld *World = GetWorld();
    UCarlaEpisode *Episode = World ? UCarlaStatics::GetCurrentEpisode(World) : nullptr;
    if (Episode == nullptr)
    {
        return;
    }

    const float DefaultRadiusCm =
        FMath::Clamp(CVarCarlaStreamingAnchorRadiusCm.GetValueOnGameThread(), 1000.0f, 150000.0f);

    TSet<FObjectKey> ActiveAnchors;
    for (const auto &Pair : Episode->GetActorRegistry())
    {
        FCarlaActor *View = Episode->FindCarlaActor(Pair.Key);
        if (View == nullptr || View->IsDormant())
        {
            continue;
        }
        AActor *Actor = View->GetActor();
        const FActorInfo *Info = View->GetActorInfo();
        if (!IsValid(Actor) || Info == nullptr)
        {
            continue;
        }

        const FActorAttribute *RoleAttr = Info->Description.Variations.Find(TEXT("role_name"));
        if (RoleAttr == nullptr)
        {
            continue;
        }

        float CustomRadiusCm = -1.0f;
        if (!ParseStreamingAnchorRole(RoleAttr->Value, CustomRadiusCm))
        {
            continue;
        }

        const float TargetRadiusCm = (CustomRadiusCm > 0.0f) ? CustomRadiusCm : DefaultRadiusCm;
        const FObjectKey Key(Actor);
        ActiveAnchors.Add(Key);

        if (const TWeakObjectPtr<UWorldPartitionStreamingSourceComponent> *Existing =
                AttachedAnchorComponents.Find(Key))
        {
            if (UWorldPartitionStreamingSourceComponent *Comp = Existing->Get())
            {
                if (Comp->Shapes.Num() > 0)
                {
                    Comp->Shapes[0].Radius = TargetRadiusCm;
                }
                if (!Comp->IsStreamingSourceEnabled())
                {
                    Comp->EnableStreamingSource();
                }
                continue;
            }
        }

        UWorldPartitionStreamingSourceComponent *StreamComp =
            NewObject<UWorldPartitionStreamingSourceComponent>(Actor, TEXT("CarlaStreamingAnchor"));
        FStreamingSourceShape Shape;
        Shape.bUseGridLoadingRange = false;
        Shape.Radius = TargetRadiusCm;
        Shape.bIsSector = false;
        StreamComp->Shapes.Add(Shape);
        StreamComp->Priority = EStreamingSourcePriority::High;
        StreamComp->TargetState = EStreamingSourceTargetState::Activated;
        StreamComp->EnableStreamingSource();
        Actor->AddInstanceComponent(StreamComp);
        StreamComp->RegisterComponent();

        AttachedAnchorComponents.Add(Key, StreamComp);
        UE_LOG(LogCarlaCitySample, Log,
               TEXT("CarlaStreaming: attached World Partition streaming source (radius %.0f cm) to actor %u (%s)"),
               TargetRadiusCm, View->GetActorId(), *Actor->GetName());
    }

    for (auto It = AttachedAnchorComponents.CreateIterator(); It; ++It)
    {
        if (!ActiveAnchors.Contains(It.Key()))
        {
            if (UWorldPartitionStreamingSourceComponent *Comp = It.Value().Get())
            {
                Comp->DisableStreamingSource();
                Comp->DestroyComponent();
            }
            It.RemoveCurrent();
        }
    }
}

void UCarlaParkedVehiclesAndStreamingSubsystem::Tick(float DeltaTime)
{
    UWorld *World = GetWorld();
    if (World == nullptr)
    {
        return;
    }
    const double Now = World->GetTimeSeconds();
    RayPins.RemoveAll(
        [Now](const FRayPin &Pin)
        {
            AActor *PinActor = Pin.Actor.Get();
            if (PinActor == nullptr)
            {
                return true;
            }
            if (Now < Pin.ExpiresAt)
            {
                return false;
            }
            PinActor->Destroy();
            return true;
        });
    if (Now - LastAnchorScanTime >= 0.2)
    {
        LastAnchorScanTime = Now;
        UpdateActorStreamingAnchors();
    }
}

bool UCarlaParkedVehiclesAndStreamingSubsystem::ShouldRefreshParkedEnvironmentObjects(
    int32 CurrentParkedCount) const
{
    UWorld *World = GetWorld();
    ACarlaGameModeBase *GameMode = World ? UCarlaStatics::GetGameMode(World) : nullptr;
    if (GameMode == nullptr)
    {
        return false;
    }

    const int32 ExposeCVar = CVarCarlaExposeParkedVehicles.GetValueOnGameThread();
    const uint64 RegSerial = GameMode->GetEnvironmentObjectsRegistrations();
    if (ExposeCVar != LastPublishedExposeCVar || RegSerial != LastEnvironmentRegistrationsSerial)
    {
        return true;
    }
    if (ExposeCVar == 0)
    {
        return false;
    }
    if (CurrentParkedCount != LastPublishedParkedCount)
    {
        const double Now = World->GetTimeSeconds();
        return (Now - LastParkedRefreshTime) >= 0.5;
    }
    return false;
}

UCarlaParkedVehiclesAndStreamingSubsystem::FCachedParkedShape
UCarlaParkedVehiclesAndStreamingSubsystem::ResolveParkedShape(
    int32 StaticMeshDescIndex,
    int16 TemplateActorIndex)
{
    if (StaticMeshDescIndex != INDEX_NONE)
    {
        if (const FCachedParkedShape *Cached = ParkedMeshShapeCache.Find(StaticMeshDescIndex))
        {
            if (Cached->bValid)
            {
                return *Cached;
            }
        }
    }

    FCachedParkedShape Out;
    UWorld *World = GetWorld();
    UMassRepresentationSubsystem *RepSub =
        World ? World->GetSubsystem<UMassRepresentationSubsystem>() : nullptr;
    if (RepSub != nullptr && StaticMeshDescIndex != INDEX_NONE)
    {
        FMassInstancedStaticMeshInfoArrayView MeshInfos =
            RepSub->GetMutableInstancedStaticMeshInfos();
        if (MeshInfos.IsValidIndex(StaticMeshDescIndex))
        {
            const FStaticMeshInstanceVisualizationDesc &Desc =
                MeshInfos[StaticMeshDescIndex].GetDesc();
            const FTransform DescOffset =
                Desc.bUseTransformOffset ? Desc.TransformOffset : FTransform::Identity;

            FBox CombinedBox(ForceInit);
            FString AssetName;
            for (const FMassStaticMeshInstanceVisualizationMeshDesc &MeshEntry : Desc.Meshes)
            {
                const UStaticMesh *Mesh = MeshEntry.Mesh.Get();
                if (Mesh == nullptr)
                {
                    continue;
                }
                const FBox MeshBox =
                    Mesh->GetBoundingBox().TransformBy(MeshEntry.LocalTransform * DescOffset);
                if (MeshBox.IsValid)
                {
                    CombinedBox += MeshBox;
                }
                if (AssetName.IsEmpty())
                {
                    AssetName = Mesh->GetPathName();
                }
            }

            if (AssetName.IsEmpty() && TemplateActorIndex != INDEX_NONE)
            {
                if (TSubclassOf<AActor> Cls = RepSub->GetTemplateActorClass(TemplateActorIndex))
                {
                    AssetName = Cls->GetPathName();
                }
            }

            if (CombinedBox.IsValid)
            {
                const FVector Ext = CombinedBox.GetExtent();
                if (Ext.X > 40.0f && Ext.Y > 30.0f && Ext.Z > 25.0f)
                {
                    crp::CityObjectLabel Label = crp::CityObjectLabel::Car;
                    if (AssetName.Contains(TEXT("Bus"), ESearchCase::IgnoreCase))
                    {
                        Label = crp::CityObjectLabel::Bus;
                    }
                    else if (AssetName.Contains(TEXT("Truck"), ESearchCase::IgnoreCase) ||
                             AssetName.Contains(TEXT("Semi"), ESearchCase::IgnoreCase) ||
                             AssetName.Contains(TEXT("Delivery"), ESearchCase::IgnoreCase))
                    {
                        Label = crp::CityObjectLabel::Truck;
                    }
                    Out.LocalOrigin = CombinedBox.GetCenter();
                    Out.Extent = Ext;
                    Out.SemanticLabel = static_cast<uint8>(Label);
                    Out.bValid = true;
                    ParkedMeshShapeCache.Add(StaticMeshDescIndex, Out);
                    return Out;
                }
            }
        }
    }

    Out.bValid = true;
    return Out;
}

void UCarlaParkedVehiclesAndStreamingSubsystem::PublishParkedEnvironmentObjects(
    const TArray<FParkedEntityRecord> &Records)
{
    UWorld *World = GetWorld();
    ACarlaGameModeBase *GameMode = World ? UCarlaStatics::GetGameMode(World) : nullptr;
    TArray<FEnvironmentObject> *EnvObjects = AccessMutableEnvironmentObjects(GameMode);
    if (EnvObjects == nullptr)
    {
        return;
    }

    EnvObjects->RemoveAllSwap(
        [](const FEnvironmentObject &Obj)
        {
            return Obj.Name.StartsWith(kParkedEnvPrefix);
        },
        EAllowShrinking::No);

    const int32 ExposeCVar = CVarCarlaExposeParkedVehicles.GetValueOnGameThread();
    LastPublishedExposeCVar = ExposeCVar;
    LastEnvironmentRegistrationsSerial = GameMode->GetEnvironmentObjectsRegistrations();
    LastParkedRefreshTime = World->GetTimeSeconds();

    if (ExposeCVar == 0)
    {
        LastPublishedParkedCount = 0;
        return;
    }

    EnvObjects->Reserve(EnvObjects->Num() + Records.Num());
    int32 Published = 0;
    for (int32 i = 0; i < Records.Num(); ++i)
    {
        const FParkedEntityRecord &Rec = Records[i];
        const FCachedParkedShape Shape =
            ResolveParkedShape(Rec.StaticMeshDescIndex, Rec.TemplateActorIndex);

        const FTransform &WorldTf = Rec.Transform;
        const FVector Loc = WorldTf.GetLocation();
        const FString Name = FString::Printf(
            TEXT("%s%d_%d"), kParkedEnvPrefix, Rec.Entity.Index, Rec.Entity.SerialNumber);
        const FString IdStr = FString::Printf(
            TEXT("%s_%d_%d_%d"),
            *Name,
            FMath::RoundToInt(Loc.X),
            FMath::RoundToInt(Loc.Y),
            FMath::RoundToInt(Loc.Z));
        const FTCHARToUTF8 Utf8Id(*IdStr);

        FEnvironmentObject EnvObj;
        EnvObj.Name = Name;
        EnvObj.IdStr = IdStr;
        EnvObj.Id = CityHash64(Utf8Id.Get(), Utf8Id.Length());
        EnvObj.Transform = WorldTf;
        // EnvironmentObject.BoundingBox in CARLA is stored in world space (unlike Actor.bounding_box).
        EnvObj.BoundingBox.Origin = WorldTf.TransformPosition(Shape.LocalOrigin);
        EnvObj.BoundingBox.Extent = Shape.Extent * WorldTf.GetScale3D().GetAbs();
        EnvObj.BoundingBox.Rotation = WorldTf.Rotator();
        EnvObj.Type = EnvironmentObjectType::Vehicle;
        EnvObj.ObjectLabel = static_cast<crp::CityObjectLabel>(Shape.SemanticLabel);
        EnvObj.CanTick = false;

        EnvObjects->Add(MoveTemp(EnvObj));
        ++Published;
    }

    LastPublishedParkedCount = Records.Num();
    UE_LOG(LogCarlaCitySample, Log,
           TEXT("CarlaParkedVehicles: published %d Mass parked vehicle(s) to world.get_environment_objects()"),
           Published);
}

UCarlaParkedVehiclesSyncProcessor::UCarlaParkedVehiclesSyncProcessor()
    : ParkedQuery(*this)
{
    ExecutionFlags = static_cast<int32>(EProcessorExecutionFlags::All);
    ProcessingPhase = EMassProcessingPhase::PostPhysics;
    bRequiresGameThreadExecution = true;
}

void UCarlaParkedVehiclesSyncProcessor::ConfigureQueries(
    const TSharedRef<FMassEntityManager> &EntityManager)
{
    ParkedQuery.AddTagRequirement<FMassTrafficParkedVehicleTag>(EMassFragmentPresence::All);
    ParkedQuery.AddRequirement<FTransformFragment>(EMassFragmentAccess::ReadOnly);
    ParkedQuery.AddRequirement<FMassRepresentationFragment>(
        EMassFragmentAccess::ReadOnly, EMassFragmentPresence::Optional);
}

void UCarlaParkedVehiclesSyncProcessor::Execute(FMassEntityManager &EntityManager,
                                                FMassExecutionContext &Context)
{
    UWorld *World = GetWorld();
    if (World == nullptr)
    {
        return;
    }
    UCarlaParkedVehiclesAndStreamingSubsystem *Sub =
        World->GetSubsystem<UCarlaParkedVehiclesAndStreamingSubsystem>();
    if (Sub == nullptr)
    {
        return;
    }

    int32 LiveParkedCount = 0;
    ParkedQuery.ForEachEntityChunk(Context,
        [&LiveParkedCount](FMassExecutionContext &ChunkCtx)
        {
            LiveParkedCount += ChunkCtx.GetNumEntities();
        });

    if (!Sub->ShouldRefreshParkedEnvironmentObjects(LiveParkedCount))
    {
        return;
    }

    TArray<UCarlaParkedVehiclesAndStreamingSubsystem::FParkedEntityRecord> Records;
    Records.Reserve(LiveParkedCount);
    ParkedQuery.ForEachEntityChunk(Context,
        [&Records](FMassExecutionContext &ChunkCtx)
        {
            const int32 Num = ChunkCtx.GetNumEntities();
            const TConstArrayView<FTransformFragment> Transforms =
                ChunkCtx.GetFragmentView<FTransformFragment>();
            const TConstArrayView<FMassRepresentationFragment> Reps =
                ChunkCtx.GetFragmentView<FMassRepresentationFragment>();
            const bool bHasRep = Reps.Num() == Num;

            for (int32 i = 0; i < Num; ++i)
            {
                UCarlaParkedVehiclesAndStreamingSubsystem::FParkedEntityRecord Rec;
                Rec.Entity = ChunkCtx.GetEntity(i);
                Rec.Transform = Transforms[i].GetTransform();
                if (bHasRep)
                {
                    Rec.StaticMeshDescIndex = Reps[i].StaticMeshDescHandle.ToIndex();
                    Rec.TemplateActorIndex = Reps[i].HighResTemplateActorIndex;
                }
                Records.Add(Rec);
            }
        });

    Sub->PublishParkedEnvironmentObjects(Records);
}
