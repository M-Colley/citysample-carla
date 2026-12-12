// Copyright (c) 2026 City Sample -> CARLA.
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#pragma once

#include "CoreMinimal.h"
#include "Mass/EntityHandle.h"
#include "MassEntityQuery.h"
#include "MassProcessor.h"

#include "CarlaMassVariableTickProcessor.generated.h"

class IConsoleVariable;

/// Measures, and with carla.MassBridge.VariableTickFix 2 sets, the time step that
/// MassTraffic integrates each vehicle with.
///
/// Vehicles far from every viewer tick at a reduced, LOD-dependent rate. On each
/// tick, MassTraffic moves a vehicle by FMassSimulationVariableTickFragment::DeltaTime
/// times its speed (MassTrafficVehicleControlProcessor.cpp:456). The engine sets that
/// step from the vehicle's earlier ticks (TMassLODTickRateController::UpdateTickRateFromLOD),
/// so it can differ from the time since the vehicle's previous tick. The processor
/// runs in MassTraffic's VehicleBehavior group, directly before
/// UMassTrafficVehicleControlProcessor, so it reads the chunk tick flags and steps
/// that vehicle control uses. That holds only without UE 5.8's Mass processing queue,
/// which CarlaMassBridgeModule.cpp turns off; with the queue on, the processor does
/// nothing.
UCLASS()
class CARLAMASSBRIDGE_API UCarlaMassVariableTickProcessor : public UMassProcessor
{
    GENERATED_BODY()

public:
    UCarlaMassVariableTickProcessor();

protected:
    virtual void ConfigureQueries(const TSharedRef<FMassEntityManager> &EntityManager) override;
    virtual void Execute(FMassEntityManager &EntityManager, FMassExecutionContext &Context) override;

private:
    FMassEntityQuery VehicleQuery;
    /// World time of each vehicle's previous tick.
    TMap<FMassEntityHandle, double> LastTick;
    IConsoleVariable *ProcessingQueue = nullptr;
    bool bQueueReported = false;

    double NextLogTime = 0.0;
    int64 NumTicks = 0;
    int64 NumLong = 0;
    int64 NumShort = 0;
    int64 NumCorrected = 0;
    double SumLongStep = 0.0;
    double SumLongElapsed = 0.0;
    double MaxExcess = 0.0;
};
