// Copyright (c) 2026 City Sample -> CARLA.
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#include "CarlaZoneGraphOverridesSubsystem.h"

#include "CarlaCitySampleLog.h"
#include "CarlaZoneGraphLaneGeometry.h"
#include "Dom/JsonObject.h"
#include "Engine/World.h"
#include "Kismet/GameplayStatics.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "Misc/ScopeLock.h"
#include "Serialization/JsonSerializer.h"
#include "ZoneGraphDelegates.h"
#include "ZoneGraphSubsystem.h"

namespace
{
    constexpr double PositionToleranceCm = 0.01;
    using FLanePaths = TMap<int32, TArray<FVector>>;

    bool ReadIndex(const FJsonObject &Object, int32 &Index)
    {
        const TSharedPtr<FJsonValue> Value = Object.TryGetField(TEXT("index"));
        double Number = 0.0;
        if (!Value.IsValid() || Value->Type != EJson::Number || !Value->TryGetNumber(Number) ||
            !(Number >= 0 && Number <= MAX_int32) || FMath::FloorToDouble(Number) != Number)
        {
            return false;
        }
        Index = static_cast<int32>(Number);
        return true;
    }

    bool ReadCoordinates(const TArray<TSharedPtr<FJsonValue>> &Values, TArrayView<double> Coordinates)
    {
        if (Values.Num() != Coordinates.Num())
        {
            return false;
        }
        for (int32 Index = 0; Index < Coordinates.Num(); ++Index)
        {
            const TSharedPtr<FJsonValue> &Value = Values[Index];
            if (Value->Type != EJson::Number || !Value->TryGetNumber(Coordinates[Index]) || !FMath::IsFinite(Coordinates[Index]))
            {
                return false;
            }
        }
        return true;
    }

    bool ReadCoordinates(const FJsonObject &Object, const TCHAR *Key, TArrayView<double> Coordinates)
    {
        const TArray<TSharedPtr<FJsonValue>> *Values = nullptr;
        return Object.TryGetArrayField(Key, Values) && ReadCoordinates(*Values, Coordinates);
    }

    bool ReadPosition(const FJsonValue &Value, FVector &Position)
    {
        const TArray<TSharedPtr<FJsonValue>> *Values = nullptr;
        double Coordinates[3];
        if (!Value.TryGetArray(Values) || !ReadCoordinates(*Values, MakeArrayView(Coordinates)))
        {
            return false;
        }
        Position = FVector(Coordinates[0], Coordinates[1], Coordinates[2]);
        return true;
    }

    bool MatchesPosition(const FVector &Actual, const FVector &Expected)
    {
        return FVector::DistSquared(Actual, Expected) <= PositionToleranceCm * PositionToleranceCm;
    }

    bool InsertWaypoints(const FJsonObject &Object, TArray<FVector> &Points)
    {
        const TArray<TSharedPtr<FJsonValue>> *Endpoints = nullptr;
        const TArray<TSharedPtr<FJsonValue>> *Waypoints = nullptr;
        FVector Start, End;
        if (Points.Num() != 2 || Object.HasField(TEXT("points")) ||
            !Object.TryGetArrayField(TEXT("endpoints"), Endpoints) || Endpoints->Num() != 2 ||
            !ReadPosition(*(*Endpoints)[0], Start) || !MatchesPosition(Points[0], Start) ||
            !ReadPosition(*(*Endpoints)[1], End) || !MatchesPosition(Points[1], End) ||
            !Object.TryGetArrayField(TEXT("waypoints"), Waypoints) || Waypoints->IsEmpty())
        {
            return false;
        }
        Points.InsertUninitialized(1, Waypoints->Num());
        for (int32 Index = 0; Index < Waypoints->Num(); ++Index)
        {
            if (!ReadPosition(*(*Waypoints)[Index], Points[Index + 1]))
            {
                return false;
            }
        }
        return true;
    }

    bool AddLane(const FJsonObject &Object, const TMap<FString, AZoneGraphData *> &Graphs,
                 TMap<AZoneGraphData *, FLanePaths> &Paths, FZoneGraphTag Pedestrian, FZoneGraphTag Crosswalk)
    {
        FString ActorName;
        int32 LaneIndex = INDEX_NONE;
        if (!Object.TryGetStringField(TEXT("actor"), ActorName) ||
            !ReadIndex(Object, LaneIndex))
        {
            return false;
        }
        AZoneGraphData *Graph = Graphs.FindRef(ActorName);
        if (Graph == nullptr || !Graph->GetStorage().Lanes.IsValidIndex(LaneIndex) ||
            Paths.FindOrAdd(Graph).Contains(LaneIndex))
        {
            return false;
        }

        const FZoneGraphStorage &Storage = Graph->GetStorage();
        const FZoneLaneData &Lane = Storage.Lanes[LaneIndex];
        TArray<FVector> Points;
        Points.Append(Storage.LanePoints.GetData() + Lane.PointsBegin, Lane.GetNumPoints());
        if (Object.HasField(TEXT("waypoints")))
        {
            if (!Lane.Tags.Contains(Pedestrian) || !Lane.Tags.Contains(Crosswalk) || !InsertWaypoints(Object, Points))
            {
                return false;
            }
            Paths.FindChecked(Graph).Add(LaneIndex, MoveTemp(Points));
            return true;
        }

        const TArray<TSharedPtr<FJsonValue>> *Moves = nullptr;
        if (!Object.TryGetArrayField(TEXT("points"), Moves) || Moves->IsEmpty() || Object.HasField(TEXT("endpoints")))
        {
            return false;
        }
        TSet<int32> Moved;
        for (const TSharedPtr<FJsonValue> &Value : *Moves)
        {
            const TSharedPtr<FJsonObject> *Move = nullptr;
            int32 PointIndex = INDEX_NONE;
            double Expected[3];
            double Offset[2];
            if (!Value->TryGetObject(Move) || !Move->IsValid() ||
                !ReadIndex(**Move, PointIndex) || PointIndex <= 0 || PointIndex >= Points.Num() - 1 ||
                Moved.Contains(PointIndex) || !ReadCoordinates(**Move, TEXT("expected"), MakeArrayView(Expected)) ||
                !ReadCoordinates(**Move, TEXT("offset"), MakeArrayView(Offset)))
            {
                return false;
            }
            FVector &Point = Points[PointIndex];
            if (!MatchesPosition(Point, FVector(Expected[0], Expected[1], Expected[2])))
            {
                return false;
            }
            Point += FVector(Offset[0], Offset[1], 0.0);
            Moved.Add(PointIndex);
        }
        Paths.FindChecked(Graph).Add(LaneIndex, MoveTemp(Points));
        return true;
    }

    bool MoveNode(const FJsonObject &Object, const TMap<FString, AZoneGraphData *> &Graphs,
                  TMap<AZoneGraphData *, FLanePaths> &Paths, TMap<AZoneGraphData *, TSet<int32>> &MovedEndpoints,
                  FZoneGraphTag Pedestrian, FZoneGraphTag Crosswalk)
    {
        const TSharedPtr<FJsonValue> ExpectedValue = Object.TryGetField(TEXT("expected"));
        FString ActorName;
        FVector Expected;
        double Offset[2];
        if (!Object.TryGetStringField(TEXT("actor"), ActorName) || !ExpectedValue.IsValid() ||
            !ReadPosition(*ExpectedValue, Expected) || !ReadCoordinates(Object, TEXT("offset"), MakeArrayView(Offset)))
        {
            return false;
        }
        AZoneGraphData *Graph = Graphs.FindRef(ActorName);
        FLanePaths *GraphPaths = Paths.Find(Graph);
        if (GraphPaths == nullptr)
        {
            return false;
        }

        const FZoneGraphStorage &Storage = Graph->GetStorage();
        const FVector Position = Expected + FVector(Offset[0], Offset[1], 0.0);
        TSet<int32> &Moved = MovedEndpoints.FindOrAdd(Graph);
        bool bCorrectedCrosswalk = false;
        for (int32 Index = 0; Index < Storage.Lanes.Num(); ++Index)
        {
            const FZoneLaneData &Lane = Storage.Lanes[Index];
            for (const bool bStart : {true, false})
            {
                const int32 Slot = bStart ? Lane.PointsBegin : Lane.GetLastPoint();
                if (!MatchesPosition(Storage.LanePoints[Slot], Expected))
                {
                    continue;
                }
                if (!Lane.Tags.Contains(Pedestrian) || Moved.Contains(Slot))
                {
                    return false;
                }
                const EZoneLaneLinkType LinkedEnd = bStart ? EZoneLaneLinkType::Incoming : EZoneLaneLinkType::Outgoing;
                for (int32 LinkIndex = Lane.LinksBegin; LinkIndex < Lane.LinksEnd; ++LinkIndex)
                {
                    const FZoneLaneLinkData &Link = Storage.LaneLinks[LinkIndex];
                    if (Link.Type == LinkedEnd)
                    {
                        const FZoneLaneData &Connected = Storage.Lanes[Link.DestLaneIndex];
                        const int32 ConnectedSlot = bStart ? Connected.GetLastPoint() : Connected.PointsBegin;
                        if (!MatchesPosition(Storage.LanePoints[ConnectedSlot], Expected))
                        {
                            return false;
                        }
                    }
                }
                TArray<FVector> &Path = GraphPaths->FindOrAdd(Index);
                if (Path.IsEmpty())
                {
                    Path.Append(Storage.LanePoints.GetData() + Lane.PointsBegin, Lane.GetNumPoints());
                }
                bCorrectedCrosswalk |= Lane.Tags.Contains(Crosswalk) && Path.Num() > Lane.GetNumPoints();
                Path[bStart ? 0 : Path.Num() - 1] = Position;
                Moved.Add(Slot);
            }
        }
        return bCorrectedCrosswalk;
    }
}

void UCarlaZoneGraphOverridesSubsystem::OnWorldBeginPlay(UWorld &World)
{
    Super::OnWorldBeginPlay(World);

    const FString Map = UGameplayStatics::GetCurrentLevelName(&World);
    const FString Filename = FPaths::Combine(FPaths::ProjectSavedDir(), TEXT("OpenDrive"), Map + TEXT(".zonegraph-overrides.json"));
    if (!FPaths::FileExists(Filename))
    {
        return;
    }

    auto WarnInvalid = [&Filename]()
    {
        UE_LOG(LogCarlaCitySample, Warning, TEXT("ZoneGraph overrides do not match the loaded graph: %s"), *Filename);
    };
    UZoneGraphSubsystem *ZoneGraph = World.GetSubsystem<UZoneGraphSubsystem>();
    FString Contents;
    FString FileMap;
    TSharedPtr<FJsonObject> Document;
    const TArray<TSharedPtr<FJsonValue>> *Lanes = nullptr;
    if (ZoneGraph == nullptr || !FFileHelper::LoadFileToString(Contents, *Filename) ||
        !FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Contents), Document) || !Document.IsValid() ||
        !Document->TryGetStringField(TEXT("map"), FileMap) || FileMap != Map ||
        !Document->TryGetArrayField(TEXT("lanes"), Lanes))
    {
        WarnInvalid();
        return;
    }

    TMap<FString, AZoneGraphData *> Graphs;
    for (const FRegisteredZoneGraphData &Registered : ZoneGraph->GetRegisteredZoneGraphData())
    {
        if (Registered.bInUse && Registered.ZoneGraphData != nullptr)
        {
            Graphs.Add(Registered.ZoneGraphData->GetName(), Registered.ZoneGraphData.Get());
        }
    }

    TMap<AZoneGraphData *, FLanePaths> Paths;
    const FZoneGraphTag Pedestrian = ZoneGraph->GetTagByName(TEXT("Pedestrian"));
    const FZoneGraphTag Crosswalk = ZoneGraph->GetTagByName(TEXT("Crosswalk"));
    for (const TSharedPtr<FJsonValue> &Value : *Lanes)
    {
        const TSharedPtr<FJsonObject> *Lane = nullptr;
        if (!Value->TryGetObject(Lane) || !Lane->IsValid() || !AddLane(**Lane, Graphs, Paths, Pedestrian, Crosswalk))
        {
            WarnInvalid();
            return;
        }
    }
    const TArray<TSharedPtr<FJsonValue>> *Nodes = nullptr;
    if (Document->HasField(TEXT("nodes")))
    {
        if (!Document->TryGetArrayField(TEXT("nodes"), Nodes))
        {
            WarnInvalid();
            return;
        }
        TMap<AZoneGraphData *, TSet<int32>> MovedEndpoints;
        for (const TSharedPtr<FJsonValue> &Value : *Nodes)
        {
            const TSharedPtr<FJsonObject> *Node = nullptr;
            if (!Value->TryGetObject(Node) || !Node->IsValid() || !MoveNode(**Node, Graphs, Paths, MovedEndpoints, Pedestrian, Crosswalk))
            {
                WarnInvalid();
                return;
            }
        }
    }
    for (const TPair<AZoneGraphData *, FLanePaths> &Graph : Paths)
    {
        if (!CarlaZoneGraphLaneGeometry::CanReplace(Graph.Key->GetStorage(), Graph.Value))
        {
            WarnInvalid();
            return;
        }
    }

    int32 ChangedLanes = 0;
    for (const TPair<AZoneGraphData *, FLanePaths> &Graph : Paths)
    {
        // Refresh lane lengths and wait slots before actors and spawners start.
        // Queued MassCrowd annotations still refer to the original graph handle.
        const FZoneGraphDataHandle Handle = Graph.Key->GetStorage().DataHandle;
        UE::ZoneGraphDelegates::OnPreZoneGraphDataRemoved.Broadcast(Graph.Key);
        {
            FScopeLock Lock(&Graph.Key->GetStorageLock());
            CarlaZoneGraphLaneGeometry::Replace(Graph.Key->GetStorageMutable(), Graph.Value);
        }
        UE::ZoneGraphDelegates::OnPostZoneGraphDataAdded.Broadcast(Graph.Key);
        check(Graph.Key->GetStorage().DataHandle == Handle);
        ChangedLanes += Graph.Value.Num();
    }
    UE_LOG(LogCarlaCitySample, Log, TEXT("Applied ZoneGraph overrides to %d lanes from %s"), ChangedLanes, *Filename);
}
