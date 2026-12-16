// Copyright (c) 2026 City Sample -> CARLA.
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#pragma once

#include "CoreMinimal.h"
#include "Mass/EntityHandle.h"
#include "MassEntityQuery.h"
#include "MassProcessor.h"
#include "Subsystems/WorldSubsystem.h"
#include "UObject/ObjectKey.h"

#include "CarlaZoneGraphGeometrySubsystem.generated.h"

class AZoneGraphData;
struct FZoneGraphStorage;

/// Repairs two City Sample ZoneGraph geometry defects in-place before MassTraffic
/// and MassCrowd build their runtime lane/wait-slot tables:
///
/// 1. Freeway ramp-mouth crosswalks (Issue #24): Epic's ZoneGraph crosswalk lanes
///    across street-level freeway ramps cut behind the protruding concrete ramp
///    side-barriers by 0.5-1.7 m, causing High-LOD MassCrowd character capsules
///    to wedge permanently against the concrete barrier end. Shifting those
///    crosswalk lanes (and their connected corner intersection lane endpoints)
///    forward into the painted yellow crosswalk clears the barriers cleanly.
/// 2. Divided-road left-turn splines (Issue #23): City Sample's raised concrete
///    median islands extend +4.5 m past the ZoneGraph road boundary into the
///    intersection, while Epic's ZoneGraph turning splines begin curving at 0 m.
///    Adding a straight lead-in / lead-out clearing the median nose before
///    curving keeps both MassTraffic and CARLA turns off the raised median.
UCLASS()
class CARLAMASSBRIDGE_API UCarlaZoneGraphGeometrySubsystem : public UWorldSubsystem
{
    GENERATED_BODY()

public:
    virtual void Initialize(FSubsystemCollectionBase &Collection) override;
    virtual void Deinitialize() override;

private:
    void OnPostZoneGraphDataAdded(const AZoneGraphData *ZoneGraphData);
    void RepairZoneGraphData(AZoneGraphData *ZoneGraphData);

    static int32 RepairRampCrosswalks(FZoneGraphStorage &Storage,
                                      int32 &OutCornerLanesAdjusted,
                                      int32 &OutRampMouths);
    static int32 RepairMedianTurns(FZoneGraphStorage &Storage,
                                   int32 &OutMedianEnds);

    FDelegateHandle OnPostZoneGraphDataAddedHandle;
    TSet<FObjectKey> PatchedZoneGraphs;
};

/// Tightens MassTraffic High-LOD PID vehicle steering lookahead in and directly
/// ahead of turning intersection lanes (Issue #23).
///
/// City Sample's DefaultPlugins.ini configures SteeringControlLaneLookAheadTime =
/// 1.5 s (12-16.5 m at city speeds), so turning physics vehicles aim straight
/// across raised median noses and corners. Replacing steering on turning
/// approaches with Ackermann pure pursuit against a 3.2-5.2 m lookahead point
/// keeps vehicles tracking the lane around the median nose.
UCLASS()
class CARLAMASSBRIDGE_API UCarlaMassTurnSteeringProcessor : public UMassProcessor
{
    GENERATED_BODY()

public:
    UCarlaMassTurnSteeringProcessor();

protected:
    virtual void ConfigureQueries(const TSharedRef<FMassEntityManager> &EntityManager) override;
    virtual void Execute(FMassEntityManager &EntityManager, FMassExecutionContext &Context) override;

private:
    FMassEntityQuery PIDVehicleQuery;
};

/// Safety net for High-LOD MassCrowd character actors blocked by static world
/// geometry (Issue #24). When a moving pedestrian's MoveTarget is behind a
/// static obstacle and CharacterMovement remains stalled with
/// bSteeringFallingBehind, probes a clear lateral sidestep with capsule sweeps
/// so the character walks around the obstacle instead of wedging indefinitely.
UCLASS()
class CARLAMASSBRIDGE_API UCarlaMassCrowdUnstuckProcessor : public UMassProcessor
{
    GENERATED_BODY()

public:
    UCarlaMassCrowdUnstuckProcessor();

protected:
    virtual void ConfigureQueries(const TSharedRef<FMassEntityManager> &EntityManager) override;
    virtual void Execute(FMassEntityManager &EntityManager, FMassExecutionContext &Context) override;

private:
    struct FStuckRecord
    {
        double FirstStuckTime = 0.0;
        double LastSeenTime = 0.0;
        FVector AnchorPos = FVector::ZeroVector;
        int32 PreferredSide = 0; // -1 left, +1 right, 0 unset
    };

    FMassEntityQuery CrowdActorQuery;
    TMap<FMassEntityHandle, FStuckRecord> StuckRecords;
    double LastPruneTime = 0.0;
};
