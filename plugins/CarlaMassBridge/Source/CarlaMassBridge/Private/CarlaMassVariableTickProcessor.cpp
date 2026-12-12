// Copyright (c) 2026 City Sample -> CARLA.
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#include "CarlaMassVariableTickProcessor.h"

#include "CarlaCitySampleLog.h"

#include "Engine/World.h"
#include "HAL/IConsoleManager.h"
#include "MassExecutionContext.h"
#include "MassSimulationLOD.h"
#include "MassTraffic.h"
#include "MassTrafficFragments.h"
#include "MassTrafficVehicleControlProcessor.h"

namespace
{
  static TAutoConsoleVariable<int32> CVarCarlaMassBridgeVariableTickFix(
      TEXT("carla.MassBridge.VariableTickFix"),
      2,
      TEXT("Time step of MassTraffic vehicles that tick at a reduced, LOD-dependent rate.\n"
           "  0: off\n"
           "  1: measure: every 10 s, log how many vehicle ticks used a step longer or\n"
           "     shorter than the time since the vehicle's previous tick\n"
           "  2: measure, and set each step to the time since the vehicle's previous tick (default)\n"
           "Needs mass.UseProcessingQueue 0, which the plugin sets at startup."),
      ECVF_Default);

  constexpr double kLogPeriodS = 10.0;
  // Records of vehicles that stopped ticking (recycled, removed) go after this.
  constexpr double kForgetAfterS = 30.0;
  // A step never exceeds this, also after a long pause.
  constexpr double kMaxStepS = 2.0;
}

UCarlaMassVariableTickProcessor::UCarlaMassVariableTickProcessor()
    : VehicleQuery(*this)
{
    ExecutionFlags = static_cast<int32>(EProcessorExecutionFlags::All);
    ProcessingPhase = EMassProcessingPhase::PrePhysics;
    bRequiresGameThreadExecution = true;
    // Where vehicle control runs, directly before it: after MassTraffic's LOD processor
    // sets the chunk tick flags and steps, and before any processor moves a vehicle.
    ExecutionOrder.ExecuteInGroup = UE::MassTraffic::ProcessorGroupNames::VehicleBehavior;
    ExecutionOrder.ExecuteAfter.Add(UE::MassTraffic::ProcessorGroupNames::FrameStart);
    ExecutionOrder.ExecuteAfter.Add(UE::MassTraffic::ProcessorGroupNames::PreVehicleBehavior);
    ExecutionOrder.ExecuteAfter.Add(UE::MassTraffic::ProcessorGroupNames::VehicleSimulationLOD);
    ExecutionOrder.ExecuteBefore.Add(UMassTrafficVehicleControlProcessor::StaticClass()->GetFName());
}

void UCarlaMassVariableTickProcessor::ConfigureQueries(
    const TSharedRef<FMassEntityManager> &EntityManager)
{
    VehicleQuery.AddTagRequirement<FMassTrafficVehicleTag>(EMassFragmentPresence::All);
    VehicleQuery.AddRequirement<FMassSimulationVariableTickFragment>(EMassFragmentAccess::ReadWrite);
    // The filter vehicle control uses: only the chunks it moves this frame.
    VehicleQuery.AddChunkRequirement<FMassSimulationVariableTickChunkFragment>(
        EMassFragmentAccess::ReadOnly);
    VehicleQuery.SetChunkFilter(&FMassSimulationVariableTickChunkFragment::ShouldTickChunkThisFrame);
}

void UCarlaMassVariableTickProcessor::Execute(FMassEntityManager &EntityManager,
                                              FMassExecutionContext &Context)
{
    const int32 Mode = CVarCarlaMassBridgeVariableTickFix.GetValueOnGameThread();
    if (ProcessingQueue == nullptr)
    {
        ProcessingQueue = IConsoleManager::Get().FindConsoleVariable(TEXT("mass.UseProcessingQueue"));
    }
    const bool bQueue = ProcessingQueue == nullptr || ProcessingQueue->GetBool();
    if (Mode > 0 && bQueue != bQueueReported)
    {
        bQueueReported = bQueue;
        if (bQueue)
        {
            UE_LOG(LogCarlaCitySample, Warning,
                   TEXT("CarlaMassBridge: variable tick: off while mass.UseProcessingQueue is 1; the "
                        "queue runs MassTraffic's vehicle processors out of step with this processor"));
        }
    }
    const UWorld *World = EntityManager.GetWorld();
    if (Mode <= 0 || bQueue || World == nullptr)
    {
        LastTick.Reset();
        return;
    }
    const double Now = World->GetTimeSeconds();
    const double Frame = FMath::Max(1.0e-3, static_cast<double>(Context.GetDeltaTimeSeconds()));
    // Half a frame of slack: the engine and this processor read the clock in different places.
    const double Slack = 0.5 * Frame;

    VehicleQuery.ForEachEntityChunk(Context, [this, Mode, Now, Slack](FMassExecutionContext &Ctx)
    {
        const TArrayView<FMassSimulationVariableTickFragment> Steps =
            Ctx.GetMutableFragmentView<FMassSimulationVariableTickFragment>();
        for (int32 i = 0; i < Ctx.GetNumEntities(); ++i)
        {
            double &Previous = LastTick.FindOrAdd(Ctx.GetEntity(i), -1.0);
            if (Previous >= 0.0)
            {
                const double Elapsed = Now - Previous;
                const double Step = static_cast<double>(Steps[i].DeltaTime);
                ++NumTicks;
                if (Step - Elapsed > Slack)
                {
                    ++NumLong;
                    SumLongStep += Step;
                    SumLongElapsed += Elapsed;
                    MaxExcess = FMath::Max(MaxExcess, Step - Elapsed);
                }
                else if (Elapsed - Step > Slack)
                {
                    ++NumShort;
                }
                if (Mode >= 2 && FMath::Abs(Step - Elapsed) > Slack)
                {
                    Steps[i].DeltaTime = static_cast<float>(FMath::Clamp(Elapsed, 0.0, kMaxStepS));
                    ++NumCorrected;
                }
            }
            Previous = Now;
        }
    });

    if (Now < NextLogTime)
    {
        return;
    }
    if (NextLogTime > 0.0 && NumTicks > 0)
    {
        UE_LOG(LogCarlaCitySample, Log,
               TEXT("CarlaMassBridge: variable tick: of %lld vehicle ticks, %lld used a step longer than the "
                    "time since the vehicle's previous tick (mean %.3f s against %.3f s, at most %.2f s too "
                    "long) and %lld a shorter one; %lld steps set to the elapsed time "
                    "(carla.MassBridge.VariableTickFix %d)"),
               NumTicks, NumLong, NumLong > 0 ? SumLongStep / NumLong : 0.0,
               NumLong > 0 ? SumLongElapsed / NumLong : 0.0, MaxExcess, NumShort, NumCorrected, Mode);
    }
    NextLogTime = Now + kLogPeriodS;
    NumTicks = NumLong = NumShort = NumCorrected = 0;
    SumLongStep = SumLongElapsed = MaxExcess = 0.0;
    for (auto It = LastTick.CreateIterator(); It; ++It)
    {
        if (Now - It.Value() > kForgetAfterS)
        {
            It.RemoveCurrent();
        }
    }
}
