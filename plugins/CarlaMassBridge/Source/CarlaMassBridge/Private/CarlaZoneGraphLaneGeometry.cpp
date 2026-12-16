// Copyright (c) 2026 City Sample -> CARLA.
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#include "CarlaZoneGraphLaneGeometry.h"

#include "ZoneGraphTypes.h"

namespace
{
    constexpr double MinimumSpacingSquared = 0.01 * 0.01;

    bool AffectsTangent(const FZoneGraphStorage &Storage, int32 Begin, const TArray<FVector> &Path, int32 Index)
    {
        return Path[Index - 1] != Storage.LanePoints[Begin + Index - 1] ||
               Path[Index + 1] != Storage.LanePoints[Begin + Index + 1];
    }
}

bool CarlaZoneGraphLaneGeometry::CanReplace(const FZoneGraphStorage &Storage, const TMap<int32, TArray<FVector>> &Paths)
{
    for (const TPair<int32, TArray<FVector>> &Change : Paths)
    {
        if (!Storage.Lanes.IsValidIndex(Change.Key))
        {
            return false;
        }
        const FZoneLaneData &Lane = Storage.Lanes[Change.Key];
        if (Change.Value.Num() < 2 || (Change.Value.Num() != Lane.GetNumPoints() && Lane.GetNumPoints() != 2))
        {
            return false;
        }
        const bool bInsertingWaypoints = Change.Value.Num() > Lane.GetNumPoints();
        if (bInsertingWaypoints)
        {
            for (int32 Index = Lane.LinksBegin; Index < Lane.LinksEnd; ++Index)
            {
                const FZoneLaneLinkData &Link = Storage.LaneLinks[Index];
                const FZoneLaneData &Adjacent = Storage.Lanes[Link.DestLaneIndex];
                if (Link.Type == EZoneLaneLinkType::Adjacent &&
                    Link.HasFlags(EZoneLaneLinkFlags::Left | EZoneLaneLinkFlags::Right) && Adjacent.Width > 0.0f)
                {
                    const TArray<FVector> *AdjacentPath = Paths.Find(Link.DestLaneIndex);
                    if (AdjacentPath == nullptr || AdjacentPath->Num() <= Adjacent.GetNumPoints())
                    {
                        return false;
                    }
                }
            }
        }
        const FBox &Bounds = Storage.Zones[Lane.ZoneIndex].Bounds;
        if ((Change.Value[0] != Storage.LanePoints[Lane.PointsBegin] && !Bounds.IsInsideOrOnXY(Change.Value[0])) ||
            (Change.Value.Last() != Storage.LanePoints[Lane.GetLastPoint()] && !Bounds.IsInsideOrOnXY(Change.Value.Last())))
        {
            return false;
        }
        for (int32 Index = 1; Index < Change.Value.Num(); ++Index)
        {
            const FVector &Point = Change.Value[Index];
            const bool bInterior = Index < Change.Value.Num() - 1;
            if (Point.ContainsNaN() || FVector::DistSquared(Point, Change.Value[Index - 1]) <= MinimumSpacingSquared)
            {
                return false;
            }
            const double StartZ = Change.Value[0].Z;
            const double EndZ = Change.Value.Last().Z;
            if (bInterior && (!Bounds.IsInsideOrOnXY(Point) ||
                (bInsertingWaypoints && (Point.Z < FMath::Min(StartZ, EndZ) || Point.Z > FMath::Max(StartZ, EndZ))) ||
                ((bInsertingWaypoints || AffectsTangent(Storage, Lane.PointsBegin, Change.Value, Index)) &&
                 FVector::DistSquared(Change.Value[Index + 1], Change.Value[Index - 1]) <= MinimumSpacingSquared)))
            {
                return false;
            }
        }
    }
    return true;
}

void CarlaZoneGraphLaneGeometry::Replace(FZoneGraphStorage &Storage, const TMap<int32, TArray<FVector>> &Paths)
{
    for (const TPair<int32, TArray<FVector>> &Change : Paths)
    {
        FZoneLaneData &Lane = Storage.Lanes[Change.Key];
        const int32 Begin = Lane.PointsBegin;
        const TArray<FVector> &Path = Change.Value;
        const int32 Added = Path.Num() - Lane.GetNumPoints();
        if (Added > 0)
        {
            // Mass adds the widths of adjacent lanes to its lateral steering space.
            // Both sides of a constrained crossing must follow their surveyed paths.
            Lane.Width = 1.0f;
            Storage.LanePoints.InsertUninitialized(Begin + 1, Added);
            Storage.LaneUpVectors.InsertUninitialized(Begin + 1, Added);
            Storage.LaneTangentVectors.InsertUninitialized(Begin + 1, Added);
            Storage.LanePointProgressions.InsertUninitialized(Begin + 1, Added);
            Lane.PointsEnd += Added;
            for (FZoneLaneData &Other : Storage.Lanes)
            {
                if (Other.PointsBegin > Begin)
                {
                    Other.PointsBegin += Added;
                    Other.PointsEnd += Added;
                }
            }
        }
        for (int32 Index = 1; Index < Path.Num() - 1; ++Index)
        {
            if (Added > 0 || AffectsTangent(Storage, Begin, Path, Index))
            {
                Storage.LaneTangentVectors[Begin + Index] = (Path[Index + 1] - Path[Index - 1]).GetSafeNormal();
            }
        }
        float Distance = 0.0f;
        Storage.LanePoints[Begin] = Path[0];
        for (int32 Index = 1; Index < Path.Num(); ++Index)
        {
            Distance += FVector::Distance(Path[Index - 1], Path[Index]);
            Storage.LanePointProgressions[Begin + Index] = Distance;
            Storage.LanePoints[Begin + Index] = Path[Index];
        }
        if (Added > 0)
        {
            const FVector StartUp = Storage.LaneUpVectors[Begin];
            const FVector EndUp = Storage.LaneUpVectors[Lane.PointsEnd - 1];
            for (int32 Index = 1; Index < Path.Num() - 1; ++Index)
            {
                const float Alpha = Storage.LanePointProgressions[Begin + Index] / Distance;
                Storage.LaneUpVectors[Begin + Index] = FMath::Lerp(StartUp, EndUp, Alpha).GetSafeNormal();
            }
        }
    }
}
