// Copyright (c) 2026 City Sample -> CARLA.
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#pragma once

// Geometry for UCarlaMassTrafficSafetyProcessor's right-of-way checks.
//
// MassTraffic has no notion of yielding: Epic's signal plans never run two
// conflicting movements at once, and its obstacle avoidance tests circles
// along a straight forward ray. Under SyncTrafficLights 2 the CARLA plan runs
// permissive left turns and turns across open crosswalks, and a CARLA car in
// the next lane falls inside that circle. These helpers test a vehicle's
// actual ZoneGraph path instead: an oriented footprint swept along the lanes
// it will drive, against other agents' footprints and predicted motion.

#include "CoreMinimal.h"
#include "ZoneGraphTypes.h"

struct FZoneGraphStorage;
struct FZoneGraphTrafficLaneData;
struct FMassTrafficZoneGraphData;

namespace CarlaRightOfWay
{
enum class EAgentKind : uint8
{
    CarlaVehicle,
    CarlaWalker,
    MassPedestrian,
};

/// A CARLA vehicle or walker, or a MassCrowd pedestrian, as a 2D oriented box.
struct FAgent
{
    FVector2D Pos = FVector2D::ZeroVector;
    FVector2D Fwd = FVector2D(1.0, 0.0);
    FVector2D Vel = FVector2D::ZeroVector;
    float Z = 0.0f;
    float HalfLen = 30.0f;
    float HalfWid = 30.0f;
    float Speed = 0.0f;
    /// rad/s, positive turning right (UE yaw). Zero for pedestrians.
    float YawRate = 0.0f;
    EAgentKind Kind = EAgentKind::MassPedestrian;
    /// CARLA actor id, 0 for Mass pedestrians.
    uint32 Id = 0;
};

/// The time interval during which an agent overlaps one path segment
/// [S0, S1] of the corridor.
struct FSegmentOccupancy
{
    float S0 = 0.0f;
    float S1 = 0.0f;
    float T0 = 0.0f;
    float T1 = 0.0f;
};
using FOccupancy = TArray<FSegmentOccupancy, TInlineAllocator<32>>;

/// One sample of a vehicle's path. S is arc length from the vehicle centre.
struct FPathSample
{
    FVector2D P = FVector2D::ZeroVector;
    FVector2D T = FVector2D(1.0, 0.0);
    float S = 0.0f;
};

/// The part of the path that runs along one lane. Lane distance D maps to
/// path arc length SAtLaneStart + D.
struct FPathSpan
{
    const FZoneGraphTrafficLaneData *Lane = nullptr;
    int32 LaneIndex = INDEX_NONE;
    float SAtLaneStart = 0.0f;
};

struct FPath
{
    TArray<FPathSample, TInlineAllocator<96>> Samples;
    TArray<FPathSpan, TInlineAllocator<4>> Spans;
    FBox2D Bounds = FBox2D(ForceInit);
};

/// Where intersection lane A (this row's lane) and lane B overlap, as lane
/// distances along each. Merge = both lanes end at the same point.
struct FLaneConflict
{
    int32 OtherLane = INDEX_NONE;
    float AIn = 0.0f;
    float AOut = 0.0f;
    float BIn = 0.0f;
    float BOut = 0.0f;
    bool bMerge = false;
};

/// Seconds to cover Distance (cm) starting at Speed (cm/s), accelerating at
/// Accel (cm/s^2) up to MaxSpeed.
float TimeToTravel(float Distance, float Speed, float Accel, float MaxSpeed);

/// Separating-axis test for two 2D oriented boxes (centre, unit forward,
/// half length along forward, half width across it).
bool BoxesOverlap(const FVector2D &CA, const FVector2D &FA, float LA, float WA,
                  const FVector2D &CB, const FVector2D &FB, float LB, float WB);

/// Samples the path from DistAlong on Lane, through NextLane and its single
/// successor, until MaxS. Near the vehicle the samples are shifted towards
/// ActualPos, so a vehicle mid lane-change is tested where it is.
void BuildPath(const FZoneGraphStorage &Storage,
               const FMassTrafficZoneGraphData &TrafficData,
               int32 LaneIndex, float DistAlong,
               const FZoneGraphTrafficLaneData *NextLane,
               float MaxS, float Step, const FVector2D &ActualPos, FPath &Out);

/// First path arc length at which a box of (HalfLen, HalfWid) centred on the
/// path overlaps the agent's current footprint, refined between samples.
bool FirstStaticOverlap(const FPath &Path, float HalfLen, float HalfWid,
                        const FAgent &Agent, float &OutS);

/// For every path segment the agent's footprint enters within Horizon seconds,
/// in path order, the interval it overlaps the corridor of CorridorHalfWidth
/// either side of the path. The agent keeps its speed and its yaw rate: a
/// straight line when YawRate is near zero, an arc otherwise.
void PredictOccupancy(const FPath &Path, const FAgent &Agent, float CorridorHalfWidth,
                      float Horizon, FOccupancy &Out);

/// Lazily computed conflict rows for intersection lanes.
class FConflictCache
{
public:
    const TArray<FLaneConflict> &Get(const FZoneGraphStorage &Storage,
                                     const FMassTrafficZoneGraphData &TrafficData,
                                     int32 LaneIndex);
    void Reset() { Rows.Reset(); }

private:
    TMap<uint64, TArray<FLaneConflict>> Rows;
};
} // namespace CarlaRightOfWay
