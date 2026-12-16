// Copyright (c) 2026 City Sample -> CARLA.
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#include "CarlaZoneGraphGeometrySubsystem.h"

#include "CarlaCitySampleLog.h"

#include "CollisionQueryParams.h"
#include "CollisionShape.h"
#include "Engine/HitResult.h"
#include "Engine/World.h"
#include "EngineUtils.h"
#include "GameFramework/CharacterMovementComponent.h"
#include "HAL/IConsoleManager.h"

#include "MassCommonFragments.h"
#include "MassCommonTypes.h"
#include "MassCrowdFragments.h"
#include "MassCrowdSubsystem.h"
#include "MassExecutionContext.h"
#include "MassMovementFragments.h"
#include "MassNavigationFragments.h"
#include "MassSimulationLOD.h"
#include "MassTraffic.h"
#include "MassTrafficActorVehiclePhysicsProcessor.h"
#include "MassTrafficFragments.h"
#include "MassTrafficInterpolation.h"
#include "MassTrafficSubsystem.h"
#include "MassTrafficVehicleControlProcessor.h"
#include "MassTrafficVehiclePhysicsProcessor.h"
#include "MassZoneGraphNavigationFragments.h"
#include "Translators/MassCharacterMovementTranslators.h"
#include "ZoneGraphData.h"
#include "ZoneGraphDelegates.h"
#include "ZoneGraphSettings.h"
#include "ZoneGraphSubsystem.h"
#include "ZoneGraphTypes.h"

namespace
{
  static TAutoConsoleVariable<int32> CVarCarlaFixRampCrosswalks(
      TEXT("carla.MassBridge.FixRampCrosswalks"),
      1,
      TEXT("Shift ZoneGraph pedestrian crosswalk lanes across street-level freeway ramps "
           "forward into the painted crosswalk so MassCrowd pedestrians clear protruding "
           "concrete ramp barriers (applied at map load before MassCrowd builds wait slots).\n"
           "  0: off (keep raw ZoneGraph)\n"
           "  1: on (default)"),
      ECVF_Default);

  static TAutoConsoleVariable<int32> CVarCarlaFixMedianTurns(
      TEXT("carla.MassBridge.FixMedianTurns"),
      1,
      TEXT("Reshape ZoneGraph intersection turning lanes beside divided-road raised medians "
           "with a straight lead-in/lead-out clearing the +4.5 m median nose before curving "
           "(applied at map load).\n"
           "  0: off (keep raw ZoneGraph)\n"
           "  1: on (default)"),
      ECVF_Default);

  static TAutoConsoleVariable<int32> CVarCarlaTightenTurnSteering(
      TEXT("carla.MassBridge.TightenTurnSteering"),
      1,
      TEXT("Use tight Ackermann pure-pursuit steering (3.2-5.2 m lookahead) for High-LOD "
           "MassTraffic physics vehicles on or approaching turning intersection lanes instead "
           "of City Sample's 1.5 s (12-16.5 m) lookahead that cuts across median noses.\n"
           "  0: off (MassTraffic default PID steering)\n"
           "  1: on (default)"),
      ECVF_Default);

  static TAutoConsoleVariable<int32> CVarCarlaUnstuckCrowdPedestrians(
      TEXT("carla.MassBridge.UnstuckCrowdPedestrians"),
      1,
      TEXT("Guide High-LOD MassCrowd character actors around static world obstacles when "
           "their MoveTarget stalls behind a barrier or pole with bSteeringFallingBehind.\n"
           "  0: off\n"
           "  1: on (default)"),
      ECVF_Default);

  FZoneGraphTag FindZoneGraphTagByName(const TCHAR *TagName)
  {
      const UZoneGraphSettings *Settings = GetDefault<UZoneGraphSettings>();
      if (Settings == nullptr)
      {
          return FZoneGraphTag::None;
      }
      for (const FZoneGraphTagInfo &Info : Settings->GetTagInfos())
      {
          if (Info.IsValid() && Info.Name == FName(TagName))
          {
              return Info.Tag;
          }
      }
      return FZoneGraphTag::None;
  }

  void RecomputeLaneGeometry(FZoneGraphStorage &Storage, int32 LaneIndex)
  {
      const FZoneLaneData &Lane = Storage.Lanes[LaneIndex];
      const int32 Begin = Lane.PointsBegin;
      const int32 End = Lane.PointsEnd;
      const int32 Count = End - Begin;
      if (Count < 2)
      {
          return;
      }

      float Dist = 0.0f;
      Storage.LanePointProgressions[Begin] = 0.0f;
      for (int32 I = Begin + 1; I < End; ++I)
      {
          Dist += static_cast<float>(FVector::Dist(Storage.LanePoints[I - 1], Storage.LanePoints[I]));
          Storage.LanePointProgressions[I] = Dist;
      }

      for (int32 I = Begin; I < End; ++I)
      {
          FVector Tan;
          if (I == Begin)
          {
              Tan = Storage.LanePoints[Begin + 1] - Storage.LanePoints[Begin];
          }
          else if (I == End - 1)
          {
              Tan = Storage.LanePoints[End - 1] - Storage.LanePoints[End - 2];
          }
          else
          {
              Tan = Storage.LanePoints[I + 1] - Storage.LanePoints[I - 1];
          }
          if (Tan.Normalize())
          {
              Storage.LaneTangentVectors[I] = Tan;
          }
      }

      if (Storage.Zones.IsValidIndex(Lane.ZoneIndex))
      {
          FBox &Bounds = Storage.Zones[Lane.ZoneIndex].Bounds;
          for (int32 I = Begin; I < End; ++I)
          {
              Bounds += Storage.LanePoints[I];
          }
      }
  }

  void ShiftLinkedCornerEndpoint(FZoneGraphStorage &Storage,
                                 int32 NeighborLaneIndex,
                                 bool bIsStartEndpoint,
                                 const FVector &NewPos)
  {
      if (!Storage.Lanes.IsValidIndex(NeighborLaneIndex))
      {
          return;
      }
      const FZoneLaneData &Lane = Storage.Lanes[NeighborLaneIndex];
      const int32 Begin = Lane.PointsBegin;
      const int32 End = Lane.PointsEnd;
      const int32 Count = End - Begin;
      if (Count < 2)
      {
          return;
      }

      const int32 TargetIdx = bIsStartEndpoint ? Begin : (End - 1);
      const FVector OldPos = Storage.LanePoints[TargetIdx];
      const FVector Delta = NewPos - OldPos;
      if (Delta.SizeSquared() < 1.0)
      {
          return;
      }

      const float TotalLen =
          FMath::Max(1.0f, Storage.LanePointProgressions[End - 1] - Storage.LanePointProgressions[Begin]);

      for (int32 I = Begin; I < End; ++I)
      {
          const float Frac =
              (Storage.LanePointProgressions[I] - Storage.LanePointProgressions[Begin]) / TotalLen;
          const float Weight = bIsStartEndpoint ? (1.0f - Frac) : Frac;
          Storage.LanePoints[I] += Delta * Weight;
      }
      Storage.LanePoints[TargetIdx] = NewPos;
      RecomputeLaneGeometry(Storage, NeighborLaneIndex);
  }

  bool IsTurningIntersectionLane(const FZoneGraphStorage &Storage, int32 LaneIndex, double MaxDot)
  {
      if (!Storage.Lanes.IsValidIndex(LaneIndex))
      {
          return false;
      }
      const FZoneLaneData &Lane = Storage.Lanes[LaneIndex];
      if (Lane.GetNumPoints() < 2)
      {
          return false;
      }
      FVector T0 = Storage.LaneTangentVectors[Lane.PointsBegin];
      FVector T1 = Storage.LaneTangentVectors[Lane.PointsEnd - 1];
      T0.Z = 0.0;
      T1.Z = 0.0;
      if (!T0.Normalize() || !T1.Normalize())
      {
          return false;
      }
      return (T0 | T1) < MaxDot;
  }
} // namespace

// ============================================================================
// UCarlaZoneGraphGeometrySubsystem
// ============================================================================

void UCarlaZoneGraphGeometrySubsystem::Initialize(FSubsystemCollectionBase &Collection)
{
    Super::Initialize(Collection);

    UWorld *World = GetWorld();
    if (World == nullptr || !World->IsGameWorld())
    {
        return;
    }

    // Repair any persistent AZoneGraphData already present before Mass subsystems build tables.
    for (TActorIterator<AZoneGraphData> It(World); It; ++It)
    {
        RepairZoneGraphData(*It);
    }

    // Initialize MassCrowd and MassTraffic BEFORE binding OnPostZoneGraphDataAdded so their
    // listeners are appended earlier in the multicast list. TMulticastDelegate::Broadcast
    // invokes listeners in reverse (LIFO) order, so binding after them guarantees our repair
    // executes before MassTraffic caches lane lengths and before MassCrowd builds wait areas.
    Collection.InitializeDependency<UZoneGraphSubsystem>();
    Collection.InitializeDependency<UMassCrowdSubsystem>();
    Collection.InitializeDependency<UMassTrafficSubsystem>();

    OnPostZoneGraphDataAddedHandle =
        UE::ZoneGraphDelegates::OnPostZoneGraphDataAdded.AddUObject(
            this, &UCarlaZoneGraphGeometrySubsystem::OnPostZoneGraphDataAdded);
}

void UCarlaZoneGraphGeometrySubsystem::Deinitialize()
{
    if (OnPostZoneGraphDataAddedHandle.IsValid())
    {
        UE::ZoneGraphDelegates::OnPostZoneGraphDataAdded.Remove(OnPostZoneGraphDataAddedHandle);
        OnPostZoneGraphDataAddedHandle.Reset();
    }
    PatchedZoneGraphs.Reset();
    Super::Deinitialize();
}

void UCarlaZoneGraphGeometrySubsystem::OnPostZoneGraphDataAdded(const AZoneGraphData *ZoneGraphData)
{
    if (ZoneGraphData == nullptr || ZoneGraphData->GetWorld() != GetWorld())
    {
        return;
    }
    RepairZoneGraphData(const_cast<AZoneGraphData *>(ZoneGraphData));
}

void UCarlaZoneGraphGeometrySubsystem::RepairZoneGraphData(AZoneGraphData *ZoneGraphData)
{
    if (!IsValid(ZoneGraphData))
    {
        return;
    }
    const FObjectKey Key(ZoneGraphData);
    if (PatchedZoneGraphs.Contains(Key))
    {
        return;
    }
    PatchedZoneGraphs.Add(Key);

    FZoneGraphStorage &Storage = ZoneGraphData->GetStorageMutable();
    if (Storage.Lanes.IsEmpty() || Storage.LanePoints.IsEmpty())
    {
        return;
    }

    const UWorld *World = GetWorld();
    const UMassCrowdSubsystem *CrowdSub = World ? World->GetSubsystem<UMassCrowdSubsystem>() : nullptr;
    const UMassTrafficSubsystem *TrafficSub = World ? World->GetSubsystem<UMassTrafficSubsystem>() : nullptr;
    const bool bCrowdBuilt =
        (CrowdSub != nullptr && Storage.DataHandle.IsValid() &&
         CrowdSub->HasCrowdDataForZoneGraph(Storage.DataHandle));
    const bool bTrafficBuilt =
        (TrafficSub != nullptr && Storage.DataHandle.IsValid() &&
         TrafficSub->HasTrafficDataForZoneGraph(Storage.DataHandle));

    {
        FScopeLock Lock(&ZoneGraphData->GetStorageLock());

        if (CVarCarlaFixRampCrosswalks.GetValueOnGameThread() != 0)
        {
            int32 CornerLanes = 0;
            int32 RampMouths = 0;
            const int32 Crosswalks = RepairRampCrosswalks(Storage, CornerLanes, RampMouths);
            if (Crosswalks > 0)
            {
                UE_LOG(LogCarlaCitySample, Log,
                       TEXT("CarlaZoneGraphGeometry: shifted %d ramp-mouth crosswalk lane(s) and %d "
                            "connected corner lane(s) clear of concrete ramp barriers across %d ramp mouth(s) "
                            "(crowdBuilt=%d trafficBuilt=%d)"),
                       Crosswalks, CornerLanes, RampMouths, bCrowdBuilt ? 1 : 0, bTrafficBuilt ? 1 : 0);
            }
        }

        if (CVarCarlaFixMedianTurns.GetValueOnGameThread() != 0)
        {
            int32 MedianEnds = 0;
            const int32 Turns = RepairMedianTurns(Storage, MedianEnds);
            if (Turns > 0)
            {
                UE_LOG(LogCarlaCitySample, Log,
                       TEXT("CarlaZoneGraphGeometry: reshaped %d divided-road turning lane(s) across %d "
                            "median end(s) to clear raised median noses (crowdBuilt=%d trafficBuilt=%d)"),
                       Turns, MedianEnds, bCrowdBuilt ? 1 : 0, bTrafficBuilt ? 1 : 0);
            }
        }
    }
}

int32 UCarlaZoneGraphGeometrySubsystem::RepairRampCrosswalks(FZoneGraphStorage &Storage,
                                                             int32 &OutCornerLanesAdjusted,
                                                             int32 &OutRampMouths)
{
    OutCornerLanesAdjusted = 0;
    OutRampMouths = 0;

    const FZoneGraphTag OnrampTag = FindZoneGraphTagByName(TEXT("Freeway Onramp"));
    const FZoneGraphTag OfframpTag = FindZoneGraphTagByName(TEXT("Freeway Offramp"));
    const FZoneGraphTag VehicleTag = FindZoneGraphTagByName(TEXT("Vehicle"));
    const FZoneGraphTag IntersectionTag = FindZoneGraphTagByName(TEXT("Intersection"));
    const FZoneGraphTag PedestrianTag = FindZoneGraphTagByName(TEXT("Pedestrian"));
    const FZoneGraphTag CrosswalkTag = FindZoneGraphTagByName(TEXT("Crosswalk"));

    if (!VehicleTag.IsValid() || !IntersectionTag.IsValid() ||
        !PedestrianTag.IsValid() || !CrosswalkTag.IsValid() ||
        (!OnrampTag.IsValid() && !OfframpTag.IsValid()))
    {
        return 0;
    }

    struct FRampMouth
    {
        FVector Anchor = FVector::ZeroVector;
        FVector OutDir = FVector::ForwardVector; // unit 2D pointing from ramp into intersection
        FVector RightDir = FVector::RightVector; // (-OutDir.Y, OutDir.X, 0)
        double LateralMin = 0.0;
        double LateralMax = 0.0;
        double MaxAlong = 0.0;
        int32 ZoneIndex = INDEX_NONE;
    };

    auto HasRampTag = [&](const FZoneGraphTagMask &Tags)
    {
        return (OnrampTag.IsValid() && Tags.Contains(OnrampTag)) ||
               (OfframpTag.IsValid() && Tags.Contains(OfframpTag));
    };

    TArray<FRampMouth> Mouths;

    for (int32 LaneIdx = 0; LaneIdx < Storage.Lanes.Num(); ++LaneIdx)
    {
        const FZoneLaneData &Lane = Storage.Lanes[LaneIdx];
        if (!HasRampTag(Lane.Tags) || Lane.GetNumPoints() < 2)
        {
            continue;
        }

        auto CheckEnd = [&](bool bIsEnd)
        {
            const EZoneLaneLinkType WantedType =
                bIsEnd ? EZoneLaneLinkType::Outgoing : EZoneLaneLinkType::Incoming;
            bool bLinksToIntersection = false;
            for (int32 LinkIdx = Lane.LinksBegin; LinkIdx < Lane.LinksEnd; ++LinkIdx)
            {
                const FZoneLaneLinkData &Link = Storage.LaneLinks[LinkIdx];
                if (Link.Type == WantedType && Storage.Lanes.IsValidIndex(Link.DestLaneIndex))
                {
                    const FZoneLaneData &Dest = Storage.Lanes[Link.DestLaneIndex];
                    if (Dest.Tags.Contains(VehicleTag) && Dest.Tags.Contains(IntersectionTag))
                    {
                        bLinksToIntersection = true;
                        break;
                    }
                }
            }
            if (!bLinksToIntersection)
            {
                return;
            }

            const int32 PtIdx = bIsEnd ? (Lane.PointsEnd - 1) : Lane.PointsBegin;
            const FVector Pos = Storage.LanePoints[PtIdx];
            FVector Dir = Storage.LaneTangentVectors[PtIdx];
            if (!bIsEnd)
            {
                Dir = -Dir;
            }
            Dir.Z = 0.0;
            if (!Dir.Normalize())
            {
                return;
            }

            // Merge with existing mouth of the same ramp zone / junction side.
            for (FRampMouth &M : Mouths)
            {
                if (M.ZoneIndex == Lane.ZoneIndex &&
                    (M.OutDir | Dir) > 0.85 &&
                    FVector::DistSquared2D(M.Anchor, Pos) < FMath::Square(1500.0) &&
                    FMath::Abs(M.Anchor.Z - Pos.Z) < 250.0)
                {
                    const FVector Rel = Pos - M.Anchor;
                    const double Along = Rel | M.OutDir;
                    const double Lat = Rel | M.RightDir;
                    M.MaxAlong = FMath::Max(M.MaxAlong, Along);
                    M.LateralMin = FMath::Min(M.LateralMin, Lat);
                    M.LateralMax = FMath::Max(M.LateralMax, Lat);
                    return;
                }
            }

            FRampMouth NewMouth;
            NewMouth.Anchor = Pos;
            NewMouth.OutDir = Dir;
            NewMouth.RightDir = FVector(-Dir.Y, Dir.X, 0.0);
            NewMouth.LateralMin = 0.0;
            NewMouth.LateralMax = 0.0;
            NewMouth.MaxAlong = 0.0;
            NewMouth.ZoneIndex = Lane.ZoneIndex;
            Mouths.Add(NewMouth);
        };

        CheckEnd(true);
        CheckEnd(false);
    }

    // Advance each mouth's anchor to its furthest forward ramp lane endpoint.
    for (FRampMouth &M : Mouths)
    {
        M.Anchor += M.OutDir * M.MaxAlong;
        M.MaxAlong = 0.0;
    }

    // Concrete ramp side-barriers extend ~20-40 cm past the ramp lane endpoint,
    // while the painted yellow crosswalk begins ~40 cm ahead and spans ~3.2 m.
    // Placing the ramp-side crosswalk lane at >= +150 cm and the intersection-side
    // opposite lane at >= +250 cm clears both barriers and kerb poles cleanly.
    constexpr double kRampSideClearanceCm = 150.0;
    constexpr double kInterSideClearanceCm = 250.0;

    TSet<int32> ShiftedCrosswalks;
    TSet<int32> AdjustedCorners;
    TSet<int32> TouchedMouths;

    for (int32 MouthIdx = 0; MouthIdx < Mouths.Num(); ++MouthIdx)
    {
        const FRampMouth &M = Mouths[MouthIdx];

        for (int32 LaneIdx = 0; LaneIdx < Storage.Lanes.Num(); ++LaneIdx)
        {
            if (ShiftedCrosswalks.Contains(LaneIdx))
            {
                continue;
            }
            const FZoneLaneData &Lane = Storage.Lanes[LaneIdx];
            if (!Lane.Tags.Contains(PedestrianTag) || !Lane.Tags.Contains(CrosswalkTag) ||
                Lane.GetNumPoints() < 2)
            {
                continue;
            }

            const FVector P0 = Storage.LanePoints[Lane.PointsBegin];
            const FVector P1 = Storage.LanePoints[Lane.PointsEnd - 1];
            const FVector Mid = 0.5 * (P0 + P1);
            if (FMath::Abs(Mid.Z - M.Anchor.Z) > 250.0)
            {
                continue;
            }

            FVector CwDir = P1 - P0;
            CwDir.Z = 0.0;
            if (!CwDir.Normalize() || FMath::Abs(CwDir | M.OutDir) > 0.5)
            {
                continue;
            }

            const double MidAlong = (Mid - M.Anchor) | M.OutDir;
            const double Lat0 = (P0 - M.Anchor) | M.RightDir;
            const double Lat1 = (P1 - M.Anchor) | M.RightDir;
            const double CwLatMin = FMath::Min(Lat0, Lat1);
            const double CwLatMax = FMath::Max(Lat0, Lat1);
            if (MidAlong < -400.0 || MidAlong > 600.0 ||
                CwLatMax < M.LateralMin - 400.0 || CwLatMin > M.LateralMax + 400.0)
            {
                continue;
            }

            // Find opposite-direction adjacent crosswalk partner (if any).
            int32 PartnerIdx = INDEX_NONE;
            for (int32 LinkIdx = Lane.LinksBegin; LinkIdx < Lane.LinksEnd; ++LinkIdx)
            {
                const FZoneLaneLinkData &Link = Storage.LaneLinks[LinkIdx];
                if (Link.Type == EZoneLaneLinkType::Adjacent &&
                    Link.HasFlags(EZoneLaneLinkFlags::OppositeDirection) &&
                    Storage.Lanes.IsValidIndex(Link.DestLaneIndex))
                {
                    const FZoneLaneData &Partner = Storage.Lanes[Link.DestLaneIndex];
                    if (Partner.Tags.Contains(CrosswalkTag) && Partner.GetNumPoints() >= 2)
                    {
                        PartnerIdx = Link.DestLaneIndex;
                        break;
                    }
                }
            }

            auto MeanAlongOf = [&](int32 Idx)
            {
                const FZoneLaneData &L = Storage.Lanes[Idx];
                const FVector A = Storage.LanePoints[L.PointsBegin];
                const FVector B = Storage.LanePoints[L.PointsEnd - 1];
                return ((0.5 * (A + B)) - M.Anchor) | M.OutDir;
            };

            TArray<TPair<int32, double>, TInlineAllocator<2>> Targets;
            if (PartnerIdx != INDEX_NONE && !ShiftedCrosswalks.Contains(PartnerIdx))
            {
                const double A0 = MeanAlongOf(LaneIdx);
                const double A1 = MeanAlongOf(PartnerIdx);
                if (A0 <= A1)
                {
                    Targets.Emplace(LaneIdx, kRampSideClearanceCm);
                    Targets.Emplace(PartnerIdx, kInterSideClearanceCm);
                }
                else
                {
                    Targets.Emplace(PartnerIdx, kRampSideClearanceCm);
                    Targets.Emplace(LaneIdx, kInterSideClearanceCm);
                }
            }
            else
            {
                Targets.Emplace(LaneIdx, kRampSideClearanceCm);
            }

            for (const TPair<int32, double> &Pair : Targets)
            {
                const int32 CwIdx = Pair.Key;
                const double TargetAlong = Pair.Value;
                const FZoneLaneData &CwLane = Storage.Lanes[CwIdx];

                bool bMoved = false;
                for (int32 PtIdx = CwLane.PointsBegin; PtIdx < CwLane.PointsEnd; ++PtIdx)
                {
                    FVector &Pt = Storage.LanePoints[PtIdx];
                    const double Along = (Pt - M.Anchor) | M.OutDir;
                    if (Along < TargetAlong)
                    {
                        Pt += M.OutDir * (TargetAlong - Along);
                        bMoved = true;
                    }
                }

                if (!bMoved)
                {
                    continue;
                }

                RecomputeLaneGeometry(Storage, CwIdx);
                ShiftedCrosswalks.Add(CwIdx);
                TouchedMouths.Add(MouthIdx);

                const FVector NewStart = Storage.LanePoints[CwLane.PointsBegin];
                const FVector NewEnd = Storage.LanePoints[CwLane.PointsEnd - 1];

                // Keep every incoming/outgoing corner intersection lane seamlessly joined.
                for (int32 LinkIdx = CwLane.LinksBegin; LinkIdx < CwLane.LinksEnd; ++LinkIdx)
                {
                    const FZoneLaneLinkData &Link = Storage.LaneLinks[LinkIdx];
                    if (Link.Type == EZoneLaneLinkType::Incoming)
                    {
                        ShiftLinkedCornerEndpoint(Storage, Link.DestLaneIndex, /*bIsStartEndpoint=*/false, NewStart);
                        AdjustedCorners.Add(Link.DestLaneIndex);
                    }
                    else if (Link.Type == EZoneLaneLinkType::Outgoing)
                    {
                        ShiftLinkedCornerEndpoint(Storage, Link.DestLaneIndex, /*bIsStartEndpoint=*/true, NewEnd);
                        AdjustedCorners.Add(Link.DestLaneIndex);
                    }
                }
            }
        }
    }

    OutCornerLanesAdjusted = AdjustedCorners.Num();
    OutRampMouths = TouchedMouths.Num();
    return ShiftedCrosswalks.Num();
}

int32 UCarlaZoneGraphGeometrySubsystem::RepairMedianTurns(FZoneGraphStorage &Storage,
                                                          int32 &OutMedianEnds)
{
    OutMedianEnds = 0;

    const FZoneGraphTag VehicleTag = FindZoneGraphTagByName(TEXT("Vehicle"));
    const FZoneGraphTag IntersectionTag = FindZoneGraphTagByName(TEXT("Intersection"));
    const FZoneGraphTag PedestrianTag = FindZoneGraphTagByName(TEXT("Pedestrian"));
    if (!VehicleTag.IsValid() || !IntersectionTag.IsValid())
    {
        return 0;
    }

    struct FMedianSideInfo
    {
        FVector MedianPos = FVector::ZeroVector;
    };

    // Map road lane index -> median midpoint for inner lanes directly flanking a raised median.
    // InnerLeavingMedian: road lanes ENDING at a divided-road median end (cars leaving into junc).
    // InnerEnteringMedian: road lanes STARTING at a divided-road median end (cars entering from junc).
    TMap<int32, FMedianSideInfo> InnerLeavingMedian;
    TMap<int32, FMedianSideInfo> InnerEnteringMedian;

    TMap<int32, TArray<int32>> RoadZones;
    for (int32 LaneIdx = 0; LaneIdx < Storage.Lanes.Num(); ++LaneIdx)
    {
        const FZoneLaneData &Lane = Storage.Lanes[LaneIdx];
        if (!Lane.Tags.Contains(VehicleTag) ||
            Lane.Tags.Contains(IntersectionTag) ||
            (PedestrianTag.IsValid() && Lane.Tags.Contains(PedestrianTag)) ||
            Lane.GetNumPoints() < 2)
        {
            continue;
        }
        RoadZones.FindOrAdd(Lane.ZoneIndex).Add(LaneIdx);
    }

    for (const TPair<int32, TArray<int32>> &Pair : RoadZones)
    {
        const TArray<int32> &ZoneLanes = Pair.Value;
        if (ZoneLanes.Num() < 2)
        {
            continue;
        }

        // Partition into opposing carriageways by 2D chord direction.
        auto LaneDir2D = [&](int32 Idx)
        {
            const FZoneLaneData &L = Storage.Lanes[Idx];
            FVector D = Storage.LanePoints[L.PointsEnd - 1] - Storage.LanePoints[L.PointsBegin];
            D.Z = 0.0;
            D.Normalize();
            return D;
        };

        const FVector RefDir = LaneDir2D(ZoneLanes[0]);
        if (RefDir.IsNearlyZero())
        {
            continue;
        }

        TArray<int32> GroupA;
        TArray<int32> GroupB;
        for (int32 Idx : ZoneLanes)
        {
            const FVector D = LaneDir2D(Idx);
            const double Dot = D | RefDir;
            if (Dot > 0.5)
            {
                GroupA.Add(Idx);
            }
            else if (Dot < -0.5)
            {
                GroupB.Add(Idx);
            }
        }
        if (GroupA.IsEmpty() || GroupB.IsEmpty())
        {
            continue;
        }

        auto CheckDividedEnd = [&](const TArray<int32> &OutLanes, const TArray<int32> &InLanes)
        {
            double BestDistSq = TNumericLimits<double>::Max();
            int32 BestOut = INDEX_NONE;
            int32 BestIn = INDEX_NONE;
            for (int32 OutIdx : OutLanes)
            {
                const FVector POut = Storage.LanePoints[Storage.Lanes[OutIdx].PointsBegin];
                for (int32 InIdx : InLanes)
                {
                    const FVector PIn = Storage.LanePoints[Storage.Lanes[InIdx].PointsEnd - 1];
                    const double D2 = FVector::DistSquared2D(POut, PIn);
                    if (D2 < BestDistSq)
                    {
                        BestDistSq = D2;
                        BestOut = OutIdx;
                        BestIn = InIdx;
                    }
                }
            }
            // Normal opposing adjacent lanes sit 400 cm apart; raised medians add >= 200 cm.
            if (BestOut == INDEX_NONE || BestIn == INDEX_NONE || BestDistSq < FMath::Square(450.0))
            {
                return;
            }
            const FVector POut = Storage.LanePoints[Storage.Lanes[BestOut].PointsBegin];
            const FVector PIn = Storage.LanePoints[Storage.Lanes[BestIn].PointsEnd - 1];
            const FVector Mid = 0.5 * (POut + PIn);
            InnerEnteringMedian.Add(BestOut, FMedianSideInfo{Mid});
            InnerLeavingMedian.Add(BestIn, FMedianSideInfo{Mid});
            ++OutMedianEnds;
        };

        CheckDividedEnd(GroupA, GroupB);
        CheckDividedEnd(GroupB, GroupA);
    }

    if (InnerLeavingMedian.IsEmpty() && InnerEnteringMedian.IsEmpty())
    {
        return 0;
    }

    // Raised median noses protrude +450 cm into the intersection; keep turning lanes
    // straight for up to 520 cm before curving (clamped to preserve turn radius).
    constexpr double kLeadCm = 520.0;
    int32 ReshapedCount = 0;

    for (int32 LaneIdx = 0; LaneIdx < Storage.Lanes.Num(); ++LaneIdx)
    {
        FZoneLaneData &Lane = Storage.Lanes[LaneIdx];
        if (!Lane.Tags.Contains(VehicleTag) || !Lane.Tags.Contains(IntersectionTag) ||
            Lane.GetNumPoints() < 2)
        {
            continue;
        }

        int32 InRoadLane = INDEX_NONE;
        int32 OutRoadLane = INDEX_NONE;
        for (int32 LinkIdx = Lane.LinksBegin; LinkIdx < Lane.LinksEnd; ++LinkIdx)
        {
            const FZoneLaneLinkData &Link = Storage.LaneLinks[LinkIdx];
            if (Link.Type == EZoneLaneLinkType::Incoming && InRoadLane == INDEX_NONE)
            {
                InRoadLane = Link.DestLaneIndex;
            }
            else if (Link.Type == EZoneLaneLinkType::Outgoing && OutRoadLane == INDEX_NONE)
            {
                OutRoadLane = Link.DestLaneIndex;
            }
        }
        if (InRoadLane == INDEX_NONE || OutRoadLane == INDEX_NONE)
        {
            continue;
        }

        const FVector P0 = Storage.LanePoints[Lane.PointsBegin];
        const FVector P1 = Storage.LanePoints[Lane.PointsEnd - 1];
        const FVector OrigT0 = Storage.LaneTangentVectors[Lane.PointsBegin];
        const FVector OrigT1 = Storage.LaneTangentVectors[Lane.PointsEnd - 1];
        const FVector OrigUp0 = Storage.LaneUpVectors[Lane.PointsBegin];
        const FVector OrigUp1 = Storage.LaneUpVectors[Lane.PointsEnd - 1];

        FVector U0 = OrigT0;
        FVector U1 = OrigT1;
        U0.Z = 0.0;
        U1.Z = 0.0;
        if (!U0.Normalize() || !U1.Normalize())
        {
            continue;
        }
        // Only reshape turning movements (> ~45 deg).
        if ((U0 | U1) > 0.70)
        {
            continue;
        }

        bool bNeedStart = false;
        if (const FMedianSideInfo *Info = InnerLeavingMedian.Find(InRoadLane))
        {
            const FVector Perp(-U0.Y, U0.X, 0.0);
            const double MedSide = (Info->MedianPos - P0) | Perp;
            const double TurnSide = (P1 - P0) | Perp;
            bNeedStart = (MedSide * TurnSide > 0.0);
        }

        bool bNeedEnd = false;
        if (const FMedianSideInfo *Info = InnerEnteringMedian.Find(OutRoadLane))
        {
            const FVector Perp(-U1.Y, U1.X, 0.0);
            const double MedSide = (Info->MedianPos - P1) | Perp;
            const double TurnSide = (P0 - P1) | Perp;
            bNeedEnd = (MedSide * TurnSide > 0.0);
        }

        if (!bNeedStart && !bNeedEnd)
        {
            continue;
        }

        const double ChordCm = FVector::Dist2D(P0, P1);
        double LsCm = bNeedStart ? kLeadCm : 0.0;
        double LeCm = bNeedEnd ? kLeadCm : 0.0;

        // Solve P0 + a*U0 = P1 - b*U1 to cap straight lead-in/out while preserving turn radius.
        const double Det = U0.X * (-U1.Y) - U0.Y * (-U1.X);
        if (FMath::Abs(Det) > 0.15)
        {
            const double Rx = P1.X - P0.X;
            const double Ry = P1.Y - P0.Y;
            const double A = (Rx * (-U1.Y) - Ry * (-U1.X)) / Det;
            const double B = (U0.X * Ry - U0.Y * Rx) / Det;
            if (A > 0.0 && B > 0.0)
            {
                LsCm = FMath::Min(LsCm, FMath::Max(0.0, A * 0.58));
                LeCm = FMath::Min(LeCm, FMath::Max(0.0, B * 0.58));
            }
        }
        else
        {
            LsCm = FMath::Min(LsCm, ChordCm * 0.30);
            LeCm = FMath::Min(LeCm, ChordCm * 0.30);
        }

        if (LsCm < 50.0 && LeCm < 50.0)
        {
            continue;
        }

        const FVector A = FVector(P0.X + U0.X * LsCm, P0.Y + U0.Y * LsCm, P0.Z);
        const FVector B = FVector(P1.X - U1.X * LeCm, P1.Y - U1.Y * LeCm, P1.Z);
        const double AbDist = FVector::Dist2D(A, B);
        if (AbDist < 100.0)
        {
            continue;
        }

        double H0 = AbDist * 0.45;
        double H1 = AbDist * 0.45;
        if (FMath::Abs(Det) > 0.15)
        {
            const double Rx = B.X - A.X;
            const double Ry = B.Y - A.Y;
            const double Aa = (Rx * (-U1.Y) - Ry * (-U1.X)) / Det;
            const double Bb = (U0.X * Ry - U0.Y * Rx) / Det;
            if (Aa > 50.0 && Bb > 50.0)
            {
                H0 = FMath::Min(Aa * 0.65, AbDist * 0.55);
                H1 = FMath::Min(Bb * 0.65, AbDist * 0.55);
            }
        }

        const FVector C0 = FVector(A.X + U0.X * H0, A.Y + U0.Y * H0, (2.0 * A.Z + B.Z) / 3.0);
        const FVector C1 = FVector(B.X - U1.X * H1, B.Y - U1.Y * H1, (A.Z + 2.0 * B.Z) / 3.0);

        struct FSample
        {
            FVector Pos;
            FVector Tan;
            double S = 0.0;
        };

        TArray<FSample> Dense;
        Dense.Reserve(64);
        if (LsCm > 1.0)
        {
            for (int32 K = 0; K < 10; ++K)
            {
                const double F = static_cast<double>(K) / 10.0;
                Dense.Add(FSample{FVector(P0.X + U0.X * LsCm * F, P0.Y + U0.Y * LsCm * F, P0.Z), U0, 0.0});
            }
        }
        for (int32 K = 0; K <= 40; ++K)
        {
            const double U = static_cast<double>(K) / 40.0;
            const double Mu = 1.0 - U;
            const FVector Pt =
                (Mu * Mu * Mu) * A +
                (3.0 * Mu * Mu * U) * C0 +
                (3.0 * Mu * U * U) * C1 +
                (U * U * U) * B;
            FVector Tan =
                (3.0 * Mu * Mu) * (C0 - A) +
                (6.0 * Mu * U) * (C1 - C0) +
                (3.0 * U * U) * (B - C1);
            Tan.Z = 0.0;
            if (!Tan.Normalize())
            {
                Tan = (K == 0) ? U0 : U1;
            }
            Dense.Add(FSample{Pt, Tan, 0.0});
        }
        if (LeCm > 1.0)
        {
            for (int32 K = 1; K <= 10; ++K)
            {
                const double F = static_cast<double>(K) / 10.0;
                Dense.Add(FSample{FVector(B.X + U1.X * LeCm * F, B.Y + U1.Y * LeCm * F, P1.Z), U1, 0.0});
            }
        }

        double TotalS = 0.0;
        Dense[0].S = 0.0;
        for (int32 I = 1; I < Dense.Num(); ++I)
        {
            TotalS += FVector::Dist2D(Dense[I - 1].Pos, Dense[I].Pos);
            Dense[I].S = TotalS;
        }
        if (TotalS < 100.0)
        {
            continue;
        }

        const int32 OrigN = Lane.GetNumPoints();
        const int32 TargetN = FMath::Max(OrigN, 6);
        TArray<double, TInlineAllocator<12>> Stations;
        Stations.Reserve(TargetN);
        Stations.Add(0.0);
        if (LsCm > 1.0 && LeCm > 1.0 && TargetN >= 4)
        {
            Stations.Add(LsCm);
            const int32 MidN = TargetN - 4;
            for (int32 J = 1; J <= MidN; ++J)
            {
                Stations.Add(LsCm + (TotalS - LsCm - LeCm) * static_cast<double>(J) / static_cast<double>(MidN + 1));
            }
            Stations.Add(TotalS - LeCm);
        }
        else if (LsCm > 1.0 && TargetN >= 3)
        {
            Stations.Add(LsCm);
            const int32 MidN = TargetN - 3;
            for (int32 J = 1; J <= MidN; ++J)
            {
                Stations.Add(LsCm + (TotalS - LsCm) * static_cast<double>(J) / static_cast<double>(MidN + 1));
            }
        }
        else if (LeCm > 1.0 && TargetN >= 3)
        {
            const int32 MidN = TargetN - 3;
            for (int32 J = 1; J <= MidN; ++J)
            {
                Stations.Add((TotalS - LeCm) * static_cast<double>(J) / static_cast<double>(MidN + 1));
            }
            Stations.Add(TotalS - LeCm);
        }
        else
        {
            for (int32 J = 1; J < TargetN - 1; ++J)
            {
                Stations.Add(TotalS * static_cast<double>(J) / static_cast<double>(TargetN - 1));
            }
        }
        Stations.Add(TotalS);

        // Allocate fresh trailing slice if OrigN < TargetN; otherwise overwrite in-place.
        int32 WriteBegin = Lane.PointsBegin;
        if (TargetN > OrigN)
        {
            WriteBegin = Storage.LanePoints.Num();
            Storage.LanePoints.AddZeroed(TargetN);
            Storage.LaneTangentVectors.AddZeroed(TargetN);
            Storage.LaneUpVectors.AddZeroed(TargetN);
            Storage.LanePointProgressions.AddZeroed(TargetN);
            Lane.PointsBegin = WriteBegin;
            Lane.PointsEnd = WriteBegin + TargetN;
        }

        for (int32 K = 0; K < TargetN; ++K)
        {
            const double St = Stations[K];
            int32 Lo = 0;
            for (int32 I = 0; I + 1 < Dense.Num(); ++I)
            {
                if (Dense[I + 1].S >= St - 1e-4)
                {
                    Lo = I;
                    break;
                }
                Lo = I;
            }
            const int32 Hi = FMath::Min(Lo + 1, Dense.Num() - 1);
            const double Seg = Dense[Hi].S - Dense[Lo].S;
            const double Alpha = (Seg > 1e-6) ? FMath::Clamp((St - Dense[Lo].S) / Seg, 0.0, 1.0) : 0.0;
            const double Frac = FMath::Clamp(St / TotalS, 0.0, 1.0);

            FVector Pos = FMath::Lerp(Dense[Lo].Pos, Dense[Hi].Pos, Alpha);
            Pos.Z = FMath::Lerp(P0.Z, P1.Z, Frac);
            FVector Tan = FMath::Lerp(Dense[Lo].Tan, Dense[Hi].Tan, Alpha);
            if (!Tan.Normalize())
            {
                Tan = Dense[Lo].Tan;
            }
            FVector Up = FMath::Lerp(OrigUp0, OrigUp1, Frac);
            if (!Up.Normalize())
            {
                Up = FVector::UpVector;
            }

            Storage.LanePoints[WriteBegin + K] = Pos;
            Storage.LaneTangentVectors[WriteBegin + K] = Tan;
            Storage.LaneUpVectors[WriteBegin + K] = Up;
        }

        // Preserve exact endpoints & tangents so incoming/outgoing road links stay C1 continuous.
        Storage.LanePoints[WriteBegin] = P0;
        Storage.LaneTangentVectors[WriteBegin] = OrigT0;
        Storage.LaneUpVectors[WriteBegin] = OrigUp0;
        Storage.LanePoints[WriteBegin + TargetN - 1] = P1;
        Storage.LaneTangentVectors[WriteBegin + TargetN - 1] = OrigT1;
        Storage.LaneUpVectors[WriteBegin + TargetN - 1] = OrigUp1;

        float Dist = 0.0f;
        Storage.LanePointProgressions[WriteBegin] = 0.0f;
        for (int32 K = 1; K < TargetN; ++K)
        {
            Dist += static_cast<float>(FVector::Dist(
                Storage.LanePoints[WriteBegin + K - 1], Storage.LanePoints[WriteBegin + K]));
            Storage.LanePointProgressions[WriteBegin + K] = Dist;
        }

        if (Storage.Zones.IsValidIndex(Lane.ZoneIndex))
        {
            FBox &Bounds = Storage.Zones[Lane.ZoneIndex].Bounds;
            for (int32 K = 0; K < TargetN; ++K)
            {
                Bounds += Storage.LanePoints[WriteBegin + K];
            }
        }

        ++ReshapedCount;
    }

    return ReshapedCount;
}

// ============================================================================
// UCarlaMassTurnSteeringProcessor
// ============================================================================

UCarlaMassTurnSteeringProcessor::UCarlaMassTurnSteeringProcessor()
    : PIDVehicleQuery(*this)
{
    bAutoRegisterWithProcessingPhases = true;
    ExecutionFlags = static_cast<int32>(EProcessorExecutionFlags::All);
    ProcessingPhase = EMassProcessingPhase::PrePhysics;
    ExecutionOrder.ExecuteInGroup = UE::MassTraffic::ProcessorGroupNames::VehicleBehavior;
    ExecutionOrder.ExecuteAfter.Add(UE::MassTraffic::ProcessorGroupNames::FrameStart);
    ExecutionOrder.ExecuteAfter.Add(UE::MassTraffic::ProcessorGroupNames::PreVehicleBehavior);
    ExecutionOrder.ExecuteAfter.Add(UE::MassTraffic::ProcessorGroupNames::VehicleSimulationLOD);
    ExecutionOrder.ExecuteAfter.Add(UMassTrafficVehicleControlProcessor::StaticClass()->GetFName());
    ExecutionOrder.ExecuteBefore.Add(UMassTrafficActorVehiclePhysicsProcessor::StaticClass()->GetFName());
    ExecutionOrder.ExecuteBefore.Add(UMassTrafficVehiclePhysicsProcessor::StaticClass()->GetFName());
}

void UCarlaMassTurnSteeringProcessor::ConfigureQueries(
    const TSharedRef<FMassEntityManager> &EntityManager)
{
    PIDVehicleQuery.AddTagRequirement<FMassTrafficVehicleTag>(EMassFragmentPresence::Any);
    PIDVehicleQuery.AddRequirement<FMassTrafficPIDVehicleControlFragment>(EMassFragmentAccess::ReadWrite);
    PIDVehicleQuery.AddRequirement<FMassTrafficVehicleControlFragment>(EMassFragmentAccess::ReadOnly);
    PIDVehicleQuery.AddRequirement<FMassZoneGraphLaneLocationFragment>(EMassFragmentAccess::ReadOnly);
    PIDVehicleQuery.AddRequirement<FTransformFragment>(EMassFragmentAccess::ReadOnly);
    PIDVehicleQuery.AddRequirement<FMassTrafficVehicleLaneChangeFragment>(
        EMassFragmentAccess::ReadOnly, EMassFragmentPresence::Optional);
    PIDVehicleQuery.AddChunkRequirement<FMassSimulationVariableTickChunkFragment>(
        EMassFragmentAccess::ReadOnly);
    PIDVehicleQuery.SetChunkFilter(&FMassSimulationVariableTickChunkFragment::ShouldTickChunkThisFrame);
    PIDVehicleQuery.AddSubsystemRequirement<UZoneGraphSubsystem>(EMassFragmentAccess::ReadOnly);
}

void UCarlaMassTurnSteeringProcessor::Execute(FMassEntityManager &EntityManager,
                                              FMassExecutionContext &Context)
{
    if (CVarCarlaTightenTurnSteering.GetValueOnAnyThread() == 0)
    {
        return;
    }

    PIDVehicleQuery.ForEachEntityChunk(Context, [](FMassExecutionContext &ChunkContext)
    {
        const UZoneGraphSubsystem &ZoneGraphSub =
            ChunkContext.GetSubsystemChecked<UZoneGraphSubsystem>();
        const TArrayView<FMassTrafficPIDVehicleControlFragment> PIDControls =
            ChunkContext.GetMutableFragmentView<FMassTrafficPIDVehicleControlFragment>();
        const TConstArrayView<FMassTrafficVehicleControlFragment> VehicleControls =
            ChunkContext.GetFragmentView<FMassTrafficVehicleControlFragment>();
        const TConstArrayView<FMassZoneGraphLaneLocationFragment> LaneLocations =
            ChunkContext.GetFragmentView<FMassZoneGraphLaneLocationFragment>();
        const TConstArrayView<FTransformFragment> Transforms =
            ChunkContext.GetFragmentView<FTransformFragment>();
        const TConstArrayView<FMassTrafficVehicleLaneChangeFragment> LaneChanges =
            ChunkContext.GetFragmentView<FMassTrafficVehicleLaneChangeFragment>();

        for (FMassExecutionContext::FEntityIterator EntityIt = ChunkContext.CreateEntityIterator();
             EntityIt; ++EntityIt)
        {
            if (!LaneChanges.IsEmpty() && LaneChanges[EntityIt].IsLaneChangeInProgress())
            {
                continue;
            }

            FMassTrafficPIDVehicleControlFragment &PID = PIDControls[EntityIt];
            const FMassTrafficVehicleControlFragment &Ctrl = VehicleControls[EntityIt];
            const FMassZoneGraphLaneLocationFragment &LaneLoc = LaneLocations[EntityIt];
            if (PID.MaxSteeringAngle <= 0.05f || Ctrl.Speed < 20.0f || !LaneLoc.LaneHandle.IsValid())
            {
                continue;
            }

            const FZoneGraphStorage *Storage =
                ZoneGraphSub.GetZoneGraphStorage(LaneLoc.LaneHandle.DataHandle);
            if (Storage == nullptr)
            {
                continue;
            }

            const bool bOnTurningInter =
                Ctrl.CurrentLaneConstData.bIsIntersectionLane &&
                IsTurningIntersectionLane(*Storage, LaneLoc.LaneHandle.Index, 0.85);

            const int32 NextLaneIdx =
                (Ctrl.NextLane != nullptr) ? Ctrl.NextLane->LaneHandle.Index : INDEX_NONE;
            const float DistToEndCm = LaneLoc.LaneLength - LaneLoc.DistanceAlongLane;
            const bool bApproachingTurningInter =
                !Ctrl.CurrentLaneConstData.bIsIntersectionLane &&
                Ctrl.NextLane != nullptr &&
                Ctrl.NextLane->ConstData.bIsIntersectionLane &&
                DistToEndCm <= 1600.0f &&
                IsTurningIntersectionLane(*Storage, NextLaneIdx, 0.85);

            if (!bOnTurningInter && !bApproachingTurningInter)
            {
                continue;
            }

            // Use tight 3.2-5.2 m pure-pursuit lookahead so vehicles stay in their lane
            // past raised median noses instead of cutting across with Epic's 1.5 s lookahead.
            const float LookAheadCm = FMath::Clamp(Ctrl.Speed * 0.50f, 320.0f, 520.0f);
            FMassTrafficPositionOnlyLaneSegment LocalSegment;
            LocalSegment.LaneHandle.Reset();
            FVector ChasePos = FVector::ZeroVector;
            UE::MassTraffic::InterpolatePositionAlongContinuousLanes(
                *Storage,
                LaneLoc.LaneHandle.Index,
                LaneLoc.LaneLength,
                NextLaneIdx,
                LaneLoc.DistanceAlongLane + LookAheadCm,
                ETrafficVehicleMovementInterpolationMethod::CubicBezier,
                LocalSegment,
                ChasePos);

            const FTransform &VehTf = Transforms[EntityIt].GetTransform();
            const FVector LocalTarget = VehTf.InverseTransformPositionNoScale(ChasePos);
            const double Dist2D = LocalTarget.Size2D();
            if (Dist2D < 50.0)
            {
                continue;
            }

            const double Alpha = FMath::Atan2(LocalTarget.Y, LocalTarget.X);
            constexpr double kWheelbaseCm = 285.0;
            const double SteerRad = FMath::Atan2(2.0 * kWheelbaseCm * FMath::Sin(Alpha), Dist2D);
            PID.Steering = FMath::Clamp(
                static_cast<float>(SteerRad) / PID.MaxSteeringAngle, -1.0f, 1.0f);

            // Prevent fast approach understeer into sharp turns (> ~60 deg).
            const bool bSharpTurn =
                (bOnTurningInter && IsTurningIntersectionLane(*Storage, LaneLoc.LaneHandle.Index, 0.50)) ||
                (bApproachingTurningInter && DistToEndCm <= 800.0f &&
                 IsTurningIntersectionLane(*Storage, NextLaneIdx, 0.50));
            if (bSharpTurn && Ctrl.Speed > 750.0f)
            {
                PID.Throttle = 0.0f;
                PID.Brake = FMath::Max(PID.Brake, 0.35f);
            }
        }
    });
}

// ============================================================================
// UCarlaMassCrowdUnstuckProcessor
// ============================================================================

UCarlaMassCrowdUnstuckProcessor::UCarlaMassCrowdUnstuckProcessor()
    : CrowdActorQuery(*this)
{
    bAutoRegisterWithProcessingPhases = true;
    ExecutionFlags = static_cast<int32>(EProcessorExecutionFlags::All);
    ProcessingPhase = EMassProcessingPhase::PrePhysics;
    bRequiresGameThreadExecution = true;
    ExecutionOrder.ExecuteInGroup = UE::Mass::ProcessorGroupNames::UpdateWorldFromMass;
    ExecutionOrder.ExecuteAfter.Add(UE::Mass::ProcessorGroupNames::Movement);
    ExecutionOrder.ExecuteAfter.Add(FName(TEXT("MassCharacterMovementToActorTranslator")));
}

void UCarlaMassCrowdUnstuckProcessor::ConfigureQueries(
    const TSharedRef<FMassEntityManager> &EntityManager)
{
    CrowdActorQuery.AddTagRequirement<FMassCrowdTag>(EMassFragmentPresence::All);
    CrowdActorQuery.AddTagRequirement<FMassCharacterMovementCopyToActorTag>(EMassFragmentPresence::All);
    CrowdActorQuery.AddRequirement<FCharacterMovementComponentWrapperFragment>(EMassFragmentAccess::ReadWrite);
    CrowdActorQuery.AddRequirement<FTransformFragment>(EMassFragmentAccess::ReadOnly);
    CrowdActorQuery.AddRequirement<FMassMoveTargetFragment>(EMassFragmentAccess::ReadOnly);
    CrowdActorQuery.AddRequirement<FMassVelocityFragment>(EMassFragmentAccess::ReadOnly);
}

void UCarlaMassCrowdUnstuckProcessor::Execute(FMassEntityManager &EntityManager,
                                              FMassExecutionContext &Context)
{
    if (CVarCarlaUnstuckCrowdPedestrians.GetValueOnGameThread() == 0)
    {
        StuckRecords.Reset();
        return;
    }

    UWorld *World = EntityManager.GetWorld();
    if (World == nullptr)
    {
        return;
    }
    const double Now = World->GetTimeSeconds();

    CrowdActorQuery.ForEachEntityChunk(Context, [this, World, Now](FMassExecutionContext &ChunkContext)
    {
        const TArrayView<FCharacterMovementComponentWrapperFragment> MoveComps =
            ChunkContext.GetMutableFragmentView<FCharacterMovementComponentWrapperFragment>();
        const TConstArrayView<FTransformFragment> Transforms =
            ChunkContext.GetFragmentView<FTransformFragment>();
        const TConstArrayView<FMassMoveTargetFragment> MoveTargets =
            ChunkContext.GetFragmentView<FMassMoveTargetFragment>();
        const TConstArrayView<FMassVelocityFragment> Velocities =
            ChunkContext.GetFragmentView<FMassVelocityFragment>();

        for (FMassExecutionContext::FEntityIterator EntityIt = ChunkContext.CreateEntityIterator();
             EntityIt; ++EntityIt)
        {
            const FMassEntityHandle Entity = ChunkContext.GetEntity(EntityIt);
            const FMassMoveTargetFragment &MoveTarget = MoveTargets[EntityIt];
            UCharacterMovementComponent *MoveComp = MoveComps[EntityIt].Component.Get();

            const bool bPotentiallyStuck =
                MoveComp != nullptr &&
                MoveTarget.GetCurrentAction() == EMassMovementAction::Move &&
                MoveTarget.bSteeringFallingBehind &&
                MoveTarget.DesiredSpeed.Get() > 30.0f &&
                Velocities[EntityIt].Value.SizeSquared2D() < FMath::Square(20.0);

            if (!bPotentiallyStuck)
            {
                StuckRecords.Remove(Entity);
                continue;
            }

            const FVector Pos = Transforms[EntityIt].GetTransform().GetLocation();
            FStuckRecord *Rec = StuckRecords.Find(Entity);
            if (Rec == nullptr || FVector::DistSquared2D(Pos, Rec->AnchorPos) > FMath::Square(45.0))
            {
                StuckRecords.Add(Entity, FStuckRecord{Now, Now, Pos, 0});
                continue;
            }
            Rec->LastSeenTime = Now;
            if (Now - Rec->FirstStuckTime < 2.0)
            {
                continue;
            }

            FVector ToTarget = MoveTarget.Center - Pos;
            ToTarget.Z = 0.0;
            const double DistToTarget = ToTarget.Size();
            if (DistToTarget < 35.0)
            {
                continue;
            }
            const FVector Fwd = ToTarget / DistToTarget;
            const FVector Right(-Fwd.Y, Fwd.X, 0.0);
            const FVector ZLift(0.0, 0.0, 95.0);

            FCollisionQueryParams Params(SCENE_QUERY_STAT(CarlaCrowdUnstuck), false);
            if (const AActor *Owner = MoveComp->GetOwner())
            {
                Params.AddIgnoredActor(Owner);
            }
            const FCollisionShape Capsule = FCollisionShape::MakeCapsule(28.0f, 60.0f);
            FHitResult DirectHit;
            const FVector DirectEnd = Pos + Fwd * FMath::Min(DistToTarget, 260.0);
            const bool bDirectBlocked = World->SweepSingleByChannel(
                DirectHit, Pos + ZLift, DirectEnd + ZLift, FQuat::Identity,
                ECC_WorldStatic, Capsule, Params);
            if (!bDirectBlocked)
            {
                continue;
            }

            // Probe left and right sidestep corridors to walk cleanly around the barrier.
            const double OffsetsCm[] = {110.0, 200.0, 300.0};
            const int32 Sides[2] = {
                (Rec->PreferredSide != 0) ? Rec->PreferredSide : 1,
                (Rec->PreferredSide != 0) ? -Rec->PreferredSide : -1};

            FVector EscapeDir = FVector::ZeroVector;
            for (double OffsetCm : OffsetsCm)
            {
                for (int32 Side : Sides)
                {
                    const FVector Waypoint = Pos + Right * (OffsetCm * Side) + Fwd * 60.0;
                    FHitResult Hit1;
                    FHitResult Hit2;
                    const bool bLeg1Blocked = World->SweepSingleByChannel(
                        Hit1, Pos + ZLift, Waypoint + ZLift, FQuat::Identity,
                        ECC_WorldStatic, Capsule, Params);
                    if (bLeg1Blocked)
                    {
                        continue;
                    }
                    const bool bLeg2Blocked = World->SweepSingleByChannel(
                        Hit2, Waypoint + ZLift, DirectEnd + ZLift, FQuat::Identity,
                        ECC_WorldStatic, Capsule, Params);
                    if (!bLeg2Blocked)
                    {
                        EscapeDir = (Waypoint - Pos).GetSafeNormal2D();
                        Rec->PreferredSide = Side;
                        break;
                    }
                }
                if (!EscapeDir.IsNearlyZero())
                {
                    break;
                }
            }

            if (EscapeDir.IsNearlyZero())
            {
                // Wall is wide: slide along the hit normal's tangent so we reach its corner.
                FVector Normal2D = DirectHit.ImpactNormal;
                Normal2D.Z = 0.0;
                if (Normal2D.Normalize())
                {
                    const FVector TangA(-Normal2D.Y, Normal2D.X, 0.0);
                    const FVector TangB = -TangA;
                    EscapeDir = ((TangA | Fwd) >= (TangB | Fwd)) ? TangA : TangB;
                }
            }

            if (!EscapeDir.IsNearlyZero())
            {
                const float DesiredSpeed = FMath::Max(110.0f, MoveTarget.DesiredSpeed.Get());
                MoveComp->RequestDirectMove(EscapeDir * DesiredSpeed, /*bForceMaxSpeed=*/false);
            }
        }
    });

    if (Now - LastPruneTime >= 10.0)
    {
        LastPruneTime = Now;
        for (auto It = StuckRecords.CreateIterator(); It; ++It)
        {
            if (Now - It.Value().LastSeenTime > 15.0)
            {
                It.RemoveCurrent();
            }
        }
    }
}
