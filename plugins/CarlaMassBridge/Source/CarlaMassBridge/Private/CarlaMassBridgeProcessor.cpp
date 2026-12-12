// Copyright (c) 2026 City Sample -> CARLA.
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#include "CarlaMassBridgeProcessor.h"
#include "CarlaMassBridgeSubsystem.h"

#include "MassCommonFragments.h"
#include "MassExecutionContext.h"
#include "MassEntityManager.h"
#include "MassMovementFragments.h"
#include "MassRepresentationFragments.h"
#include "MassTrafficFragments.h"
#include "MassTrafficVehicleSimulationTrait.h"
#include "MassCrowdFragments.h"

#include "Mass/EntityFragments.h"

#include "Engine/World.h"
#include "HAL/IConsoleManager.h"

namespace
{
  // Off by default. Read every frame so it can be flipped at runtime, and so
  // that flipping it OFF gets a chance to tear the proxies down rather than
  // freezing them in the registry.
  //
  // There is no interactive console on the server this project runs
  // (Run-CarlaCity.ps1 launches -game with stdout redirected), so set it from
  // Config/DefaultEngine.ini under [SystemSettings], or pass
  // -ExecCmds="carla.MassBridge.Enable 1" via Run-CarlaCity.ps1 -ExecCmds.
  static TAutoConsoleVariable<int32> CVarCarlaMassBridge(
      TEXT("carla.MassBridge.Enable"),
      0,
      TEXT("Mirror MassTraffic and MassCrowd entities into CARLA's actor registry as "
           "dormant read-only proxies so world.get_actors() sees them.\n"
           "  0: off (default)\n"
           "  1: on"),
      ECVF_Default);

  // Every proxy costs a registry entry and a slot in every world snapshot.
  // Mirroring all 1,250 Mass vehicles and 2,500 MassCrowd pedestrians on
  // Small_City_LVL ran at 29.7-30.8 Hz, against 28.5-36.6 Hz with the former
  // 150/100 caps, so the default mirrors everything. A positive value keeps
  // the entities nearest the hero.
  static TAutoConsoleVariable<int32> CVarCarlaMassBridgeMax(
      TEXT("carla.MassBridge.MaxProxies"),
      -1,
      TEXT("Maximum number of Mass VEHICLES mirrored per frame, nearest the hero first. "
           "Negative (default) mirrors every vehicle; 0 removes all proxies."),
      ECVF_Default);

  // Pedestrians get their own budget rather than sharing one. City Sample runs
  // far more crowd entities than vehicles near the camera, so a shared cap
  // filled up with pedestrians and the traffic vanished from get_actors().
  static TAutoConsoleVariable<int32> CVarCarlaMassBridgeMaxWalkers(
      TEXT("carla.MassBridge.MaxWalkers"),
      -1,
      TEXT("Maximum number of MassCrowd pedestrians mirrored per frame, nearest the hero "
           "first. Negative (default) mirrors every pedestrian; 0 mirrors none."),
      ECVF_Default);
}

UCarlaMassBridgeProcessor::UCarlaMassBridgeProcessor()
    : VehicleQuery(*this), TrailerQuery(*this), CrowdQuery(*this)
{
    ExecutionFlags = static_cast<int32>(EProcessorExecutionFlags::All);
    ProcessingPhase = EMassProcessingPhase::PostPhysics;
    bRequiresGameThreadExecution = true;
}

void UCarlaMassBridgeProcessor::ConfigureQueries(
    const TSharedRef<FMassEntityManager> &EntityManager)
{
    // Same shape MassTrafficVehicleVisualizationProcessor uses, plus optional
    // representation and simulation dimension fragments for exact per-vehicle bounds.
    VehicleQuery.AddTagRequirement<FMassTrafficVehicleTag>(EMassFragmentPresence::All);
    VehicleQuery.AddRequirement<FTransformFragment>(EMassFragmentAccess::ReadOnly);
    VehicleQuery.AddRequirement<FMassVelocityFragment>(
        EMassFragmentAccess::ReadOnly, EMassFragmentPresence::Optional);
    VehicleQuery.AddRequirement<FMassRepresentationFragment>(
        EMassFragmentAccess::ReadOnly, EMassFragmentPresence::Optional);
    VehicleQuery.AddRequirement<FAgentRadiusFragment>(
        EMassFragmentAccess::ReadOnly, EMassFragmentPresence::Optional);
    VehicleQuery.AddConstSharedRequirement<FMassTrafficVehicleSimulationParameters>(
        EMassFragmentPresence::Optional);

    TrailerQuery.AddTagRequirement<FMassTrafficVehicleTrailerTag>(EMassFragmentPresence::All);
    TrailerQuery.AddRequirement<FTransformFragment>(EMassFragmentAccess::ReadOnly);
    TrailerQuery.AddRequirement<FMassVelocityFragment>(
        EMassFragmentAccess::ReadOnly, EMassFragmentPresence::Optional);
    TrailerQuery.AddRequirement<FMassRepresentationFragment>(
        EMassFragmentAccess::ReadOnly, EMassFragmentPresence::Optional);
    TrailerQuery.AddRequirement<FAgentRadiusFragment>(
        EMassFragmentAccess::ReadOnly, EMassFragmentPresence::Optional);
    TrailerQuery.AddConstSharedRequirement<FMassTrafficVehicleSimulationParameters>(
        EMassFragmentPresence::Optional);

    // Epic's pedestrians. Same shape, different tag: MassCrowd marks its
    // entities with FMassCrowdTag, and they carry the same transform and
    // velocity fragments the vehicles do.
    CrowdQuery.AddTagRequirement<FMassCrowdTag>(EMassFragmentPresence::All);
    CrowdQuery.AddRequirement<FTransformFragment>(EMassFragmentAccess::ReadOnly);
    CrowdQuery.AddRequirement<FMassVelocityFragment>(
        EMassFragmentAccess::ReadOnly, EMassFragmentPresence::Optional);
    CrowdQuery.AddRequirement<FAgentRadiusFragment>(
        EMassFragmentAccess::ReadOnly, EMassFragmentPresence::Optional);
}

void UCarlaMassBridgeProcessor::Execute(FMassEntityManager &EntityManager,
                                        FMassExecutionContext &Context)
{
    UWorld *World = GetWorld();
    if (World == nullptr)
    {
        return;
    }
    UCarlaMassBridgeSubsystem *Bridge =
        World->GetSubsystem<UCarlaMassBridgeSubsystem>();
    if (Bridge == nullptr)
    {
        return;
    }

    // The off path must TEAR DOWN, not just skip. Returning early here would
    // leave every proxy registered at its last transform, so `Enable 0` would
    // appear to leak hundreds of frozen actors instead of restoring baseline.
    if (CVarCarlaMassBridge.GetValueOnGameThread() == 0)
    {
        if (Bridge->NumProxies() > 0)
        {
            Bridge->RemoveAllProxies();
        }
        return;
    }

    const int32 MaxProxiesSetting = CVarCarlaMassBridgeMax.GetValueOnGameThread();
    const int32 MaxProxies = MaxProxiesSetting < 0 ? MAX_int32 : MaxProxiesSetting;
    if (MaxProxies == 0)
    {
        Bridge->RemoveAllProxies();
        return;
    }

    Bridge->BeginFrame();

    // Mirror the entities NEAREST the observer, not the first N the query
    // happens to yield.
    const FVector Origin = Bridge->GetObserverLocation();

    struct FCandidate
    {
        FMassEntityHandle Entity;
        FTransform Transform;
        FVector Velocity;
        UCarlaMassBridgeSubsystem::FEntityShapeHint Shape;
        double DistSq;
    };

    const auto GatherVehicleChunk = [&Origin](FMassExecutionContext &Ctx,
                                              bool bIsTrailer,
                                              TArray<FCandidate> &OutCandidates)
    {
        const int32 Num = Ctx.GetNumEntities();
        const TConstArrayView<FTransformFragment> Transforms =
            Ctx.GetFragmentView<FTransformFragment>();
        const TConstArrayView<FMassVelocityFragment> Velocities =
            Ctx.GetFragmentView<FMassVelocityFragment>();
        const TConstArrayView<FMassRepresentationFragment> Reps =
            Ctx.GetFragmentView<FMassRepresentationFragment>();
        const TConstArrayView<FAgentRadiusFragment> Radii =
            Ctx.GetFragmentView<FAgentRadiusFragment>();
        const FMassTrafficVehicleSimulationParameters *SimParams =
            Ctx.GetConstSharedFragmentPtr<FMassTrafficVehicleSimulationParameters>();

        const bool bHasVelocity = Velocities.Num() == Num;
        const bool bHasRep = Reps.Num() == Num;
        const bool bHasRadius = Radii.Num() == Num;

        OutCandidates.Reserve(OutCandidates.Num() + Num);
        for (int32 i = 0; i < Num; ++i)
        {
            const FTransform &T = Transforms[i].GetTransform();
            UCarlaMassBridgeSubsystem::FEntityShapeHint Hint;
            Hint.bIsTrailer = bIsTrailer;
            if (bHasRep)
            {
                Hint.StaticMeshDescIndex = Reps[i].StaticMeshDescHandle.ToIndex();
                Hint.HighResTemplateActorIndex = Reps[i].HighResTemplateActorIndex;
                Hint.LowResTemplateActorIndex = Reps[i].LowResTemplateActorIndex;
            }
            if (SimParams != nullptr)
            {
                Hint.SimHalfLengthCm = SimParams->HalfLength;
                Hint.SimHalfWidthCm = SimParams->HalfWidth;
            }
            if (bHasRadius)
            {
                Hint.AgentRadiusCm = Radii[i].Radius;
            }
            OutCandidates.Add(FCandidate{
                Ctx.GetEntity(i),
                T,
                bHasVelocity ? Velocities[i].Value : FVector::ZeroVector,
                Hint,
                FVector::DistSquared(T.GetLocation(), Origin)});
        }
    };

    if (MaxProxies > 0)
    {
        TArray<FCandidate> VehicleCandidates;
        VehicleQuery.ForEachEntityChunk(Context,
            [&GatherVehicleChunk, &VehicleCandidates](FMassExecutionContext &Ctx)
            {
                GatherVehicleChunk(Ctx, false, VehicleCandidates);
            });
        TrailerQuery.ForEachEntityChunk(Context,
            [&GatherVehicleChunk, &VehicleCandidates](FMassExecutionContext &Ctx)
            {
                GatherVehicleChunk(Ctx, true, VehicleCandidates);
            });

        if (VehicleCandidates.Num() > MaxProxies)
        {
            VehicleCandidates.Sort([](const FCandidate &A, const FCandidate &B)
                {
                    return A.DistSq < B.DistSq;
                });
            VehicleCandidates.SetNum(MaxProxies, EAllowShrinking::No);
        }
        for (const FCandidate &C : VehicleCandidates)
        {
            Bridge->SyncEntity(
                C.Entity, C.Transform, C.Velocity,
                UCarlaMassBridgeSubsystem::EProxyKind::Vehicle, C.Shape);
        }
    }

    const int32 WalkerSetting = CVarCarlaMassBridgeMaxWalkers.GetValueOnGameThread();
    const int32 WalkerBudget = WalkerSetting < 0 ? MAX_int32 : WalkerSetting;
    if (WalkerBudget > 0)
    {
        TArray<FCandidate> CrowdCandidates;
        CrowdQuery.ForEachEntityChunk(Context,
            [&CrowdCandidates, &Origin](FMassExecutionContext &Ctx)
            {
                const int32 Num = Ctx.GetNumEntities();
                const TConstArrayView<FTransformFragment> Transforms =
                    Ctx.GetFragmentView<FTransformFragment>();
                const TConstArrayView<FMassVelocityFragment> Velocities =
                    Ctx.GetFragmentView<FMassVelocityFragment>();
                const TConstArrayView<FAgentRadiusFragment> Radii =
                    Ctx.GetFragmentView<FAgentRadiusFragment>();
                const bool bHasVelocity = Velocities.Num() == Num;
                const bool bHasRadius = Radii.Num() == Num;

                CrowdCandidates.Reserve(CrowdCandidates.Num() + Num);
                for (int32 i = 0; i < Num; ++i)
                {
                    const FTransform &T = Transforms[i].GetTransform();
                    UCarlaMassBridgeSubsystem::FEntityShapeHint Hint;
                    if (bHasRadius)
                    {
                        Hint.AgentRadiusCm = Radii[i].Radius;
                    }
                    CrowdCandidates.Add(FCandidate{
                        Ctx.GetEntity(i),
                        T,
                        bHasVelocity ? Velocities[i].Value : FVector::ZeroVector,
                        Hint,
                        FVector::DistSquared(T.GetLocation(), Origin)});
                }
            });

        if (CrowdCandidates.Num() > WalkerBudget)
        {
            CrowdCandidates.Sort([](const FCandidate &A, const FCandidate &B)
                {
                    return A.DistSq < B.DistSq;
                });
            CrowdCandidates.SetNum(WalkerBudget, EAllowShrinking::No);
        }
        for (const FCandidate &C : CrowdCandidates)
        {
            Bridge->SyncEntity(
                C.Entity, C.Transform, C.Velocity,
                UCarlaMassBridgeSubsystem::EProxyKind::Walker, C.Shape);
        }
    }

    Bridge->EndFrame();
}
