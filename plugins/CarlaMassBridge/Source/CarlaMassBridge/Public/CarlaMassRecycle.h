// Copyright (c) 2026 City Sample -> CARLA.
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#pragma once

#include "CoreMinimal.h"
#include "Mass/EntityHandle.h"

struct FMassActorFragment;
struct FMassEntityManager;
struct FMassRepresentationFragment;
struct FMassRepresentationLODFragment;
struct FMassTrafficVehicleControlFragment;
class UMassRepresentationSubsystem;
class UWorld;

/// Takes MassTraffic vehicles out of play the way Epic does it.
///
/// Epic does not destroy traffic entities: they hold lane links to other
/// entities and destroying one crashes
/// (MassTrafficRecycleVehiclesOverlappingPlayersProcessor.cpp:107). The entity
/// swaps FMassTrafficVehicleTag for FMassTrafficRecyclableVehicleTag, and
/// UMassTrafficOverseerProcessor later moves it to free space on a lane away
/// from the player and swaps the tag back. RelocateRecyclableVehicles does the
/// same for the vehicles the Overseer leaves in place.
namespace CarlaMassRecycle
{
/// Stops the vehicle, releases its visual actor, sets representation None and LOD Off, and
/// returns a lane reservation held through bCantStopAtLaneExit (as Epic does in
/// MassTrafficVehicleControlProcessor.cpp:91-104). The caller swaps
/// FMassTrafficVehicleTag for FMassTrafficRecyclableVehicleTag (deferred inside processors).
///
/// The reservation has to be returned here: the Overseer never relocates a vehicle
/// with bCantStopAtLaneExit set (MassTrafficMovement.cpp:571-576), and
/// MassTrafficVehicleControlProcessor, the only other place that clears it, no longer
/// sees the entity after the tag swap. NumReservedVehiclesOnLane is a uint8 and is not
/// decremented below zero.
///
/// The vehicle stays linked into its lane (NumVehiclesOnLane, NextVehicle links) until
/// the Overseer or RelocateRecyclableVehicles relocates it. Unlinking it here would make
/// the Overseer remove it a second time.
CARLAMASSBRIDGE_API void PrepareTrafficVehicleForRecycle(FMassEntityHandle Entity,
    FMassTrafficVehicleControlFragment &Control, FMassActorFragment *Actor,
    FMassRepresentationFragment *Rep, FMassRepresentationLODFragment *RepLOD,
    UMassRepresentationSubsystem *RepSub);

/// Game thread, outside Mass processing: the above plus the tag swap. A trailer recycles
/// its tractor too. Returns false if the entity is not a live traffic vehicle.
CARLAMASSBRIDGE_API bool RecycleTrafficVehicleNow(FMassEntityManager &EntityManager,
    FMassEntityHandle Entity, UWorld *World);

/// Releases the Mass visual actor of any entity (vehicle, trailer, pedestrian) at once.
/// Outside Mass processing only. Returns true if an actor or spawn request was released.
CARLAMASSBRIDGE_API bool ReleaseVisualNow(FMassEntityManager &EntityManager,
    FMassEntityHandle Entity, UWorld *World);

/// What one RelocateRecyclableVehicles call found and did.
struct FRelocationSweep
{
    int32 Recyclable = 0;    ///< recyclable traffic vehicles
    int32 Relocated = 0;     ///< moved to a free lane and made traffic vehicles again
    int32 NoLane = 0;        ///< eligible, but no free lane far enough from it and the observers
    int32 Unlinked = 0;      ///< eligible, but without lane data, or TeleportVehicleToAnotherLane refused it
    int32 Relinked = 0;      ///< relocated although its lane's next-vehicle links did not reach it
    int32 FreeLanes = 0;     ///< empty lanes nobody approaches
    int32 OverseerLanes = -1; ///< lanes the Overseer would move a vehicle to (-1: no player view)
    int32 OverseerVisible = 0; ///< recyclable vehicles the Overseer's query matches
};

/// Game thread, outside Mass processing. Moves each recyclable traffic vehicle that is in
/// Eligible to a random point in the back half of an empty, open, non-intersection lane,
/// picked among the free lanes farthest from Observers, and makes it a traffic vehicle
/// again. This is what UMassTrafficOverseerProcessor does, through the same exported
/// UE::MassTraffic::TeleportVehicleToAnotherLane.
///
/// The Overseer never does it here: its recyclable query requires
/// FMassTrafficVehicleDamageFragment (MassTrafficOverseerProcessor.cpp:46), and the City
/// Sample traffic vehicles have none (mass.LogArchetypes). A recycled vehicle then stays
/// linked into its lane, invisible and stopped: the vehicles behind it queue, and an
/// intersection waiting for its lane to clear never advances. This sweep replaces the
/// Overseer's 500 m limits (LeastBusiestLaneDistanceToPlayerRange from the player view,
/// MinTransferDistance from the vehicle) with 50 m from the observers and 200 m from the
/// vehicle.
///
/// A recycled vehicle can be missing from its lane's next-vehicle links: on
/// Small_City_LVL, one vehicle stayed so for 23 minutes after a handover. The Overseer
/// matched it (MassTraffic adds the damage fragment at Medium and High simulation LOD),
/// failed to move it every frame, and logged 2,068,398 errors (418 MB). Nothing the links reach leads to such
/// a vehicle, so the sweep makes it its lane's tail for the teleport, which hands the tail
/// back (carla.MassBridge.TestDropFromLaneLinks creates the state).
///
/// OutRecyclable receives the vehicles still recyclable afterwards. Passing it back as
/// Eligible on the next call leaves the Overseer the first chance at every vehicle.
CARLAMASSBRIDGE_API FRelocationSweep RelocateRecyclableVehicles(FMassEntityManager &EntityManager,
    UWorld *World, TConstArrayView<FVector> Observers, const TSet<FMassEntityHandle> &Eligible,
    TSet<FMassEntityHandle> &OutRecyclable, int32 MaxMoves);
}
