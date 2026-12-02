// Copyright (c) 2026 City Sample -> CARLA.
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#include "CarlaVehicleMirrorSubsystem.h"

#include "CarlaCitySampleLog.h"

#include "Carla/Actor/ActorInfo.h"
#include "Carla/Actor/ActorRegistry.h"
#include "Carla/Actor/CarlaActor.h"
#include "Carla/Game/CarlaEpisode.h"
#include "Carla/Game/CarlaStatics.h"
#include "Carla/Game/Tagger.h"
#include "Carla/Sensor/SceneCaptureSensor.h"
#include "Carla/Vehicle/CarlaWheeledVehicle.h"

#include "Components/SceneCaptureComponent2D.h"
#include "Components/SkeletalMeshComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/SkeletalMesh.h"
#include "Engine/StaticMesh.h"
#include "Engine/TextureRenderTarget2D.h"
#include "Engine/World.h"
#include "EngineUtils.h"
#include "GameFramework/Pawn.h"
#include "GameFramework/PlayerController.h"
#include "HAL/IConsoleManager.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Materials/MaterialInterface.h"
#include "PixelFormat.h"
#include "ProceduralMeshComponent.h"
#include "RawIndexBuffer.h"
#include "Rendering/SkeletalMeshLODRenderData.h"
#include "Rendering/SkeletalMeshRenderData.h"
#include "StaticMeshResources.h"

#if WITH_EDITOR
#include "ShaderCompiler.h"
#endif

#if WITH_EDITORONLY_DATA
#include "MeshDescription.h"
#include "StaticMeshAttributes.h"
#endif

namespace
{
  namespace crp = carla::rpc;

  static TAutoConsoleVariable<int32> CVarCarlaMirrorsEnable(
      TEXT("carla.Mirrors.Enable"),
      1,
      TEXT("Attach real-time rear-view and wing-mirror render targets to active CARLA vehicles.\n"
           "  0: off\n"
           "  1: on (default)"),
      ECVF_Default);

  static TAutoConsoleVariable<int32> CVarCarlaMirrorsMaxVehicles(
      TEXT("carla.Mirrors.MaxVehicles"),
      2,
      TEXT("Maximum number of CARLA vehicles equipped with live mirror render targets at once."),
      ECVF_Default);

  static TAutoConsoleVariable<float> CVarCarlaMirrorsActiveDistanceM(
      TEXT("carla.Mirrors.ActiveDistanceMeters"),
      15.0f,
      TEXT("Only render a vehicle's mirror scene captures when a CARLA camera sensor or "
           "spectator/player view is within this distance (metres)."),
      ECVF_Default);

  static TAutoConsoleVariable<float> CVarCarlaMirrorsResolutionScale(
      TEXT("carla.Mirrors.ResolutionScale"),
      1.0f,
      TEXT("Resolution multiplier for mirror render targets (1.0 = 512x192 center, 384x256 wing)."),
      ECVF_Default);

  static TAutoConsoleVariable<float> CVarCarlaMirrorsBrightness(
      TEXT("carla.Mirrors.Brightness"),
      0.90f,
      TEXT("Reflectance multiplier for automotive mirror render targets (default 0.90)."),
      ECVF_Default);

  struct FExtractedTri
  {
    USceneComponent *OwnerComp = nullptr;
    FTransform CompToActor = FTransform::Identity;
    FVector P[3];       // Vehicle actor local space (cm)
    FVector N[3];       // Shading normals in vehicle actor local space
    FVector FaceNormal; // Unit rear-facing normal in vehicle actor space (X < 0)
    FVector Centroid;   // Vehicle actor space
    double AreaCm2 = 0.0;
    bool bExplicitMirrorSlot = false;
  };

  struct FMirrorCluster
  {
    USceneComponent *OwnerComp = nullptr;
    FTransform CompToActor = FTransform::Identity;
    TArray<FExtractedTri> Tris;
    FBox BoundsActor{ForceInit};
    FVector AvgNormalActor = FVector(-1.0, 0.0, 0.0);
    double TotalAreaCm2 = 0.0;
    bool bExplicit = false;
  };

  bool HasExplicitMirrorName(const FString &SlotName, const UMaterialInterface *Mat)
  {
    const FString LowerSlot = SlotName.ToLower();
    const FString LowerMat = Mat ? Mat->GetName().ToLower() : FString();
    const bool bMentionsMirror =
        LowerSlot.Contains(TEXT("mirror")) || LowerMat.Contains(TEXT("mirror"));
    if (!bMentionsMirror)
    {
      return false;
    }
    // Exclude combined bodywork/window atlas names (e.g. "BodyworkMatMirrorWindow"
    // on parked car meshes) where mirror UVs share one section with the whole body.
    if (LowerSlot.Contains(TEXT("bodywork")) || LowerSlot.Contains(TEXT("window")) ||
        LowerSlot.Contains(TEXT("plastic")) || LowerMat.Contains(TEXT("bodywork")) ||
        LowerMat.Contains(TEXT("window")))
    {
      return false;
    }
    return true;
  }

  bool ShouldSkipNonMirrorMaterial(const FString &SlotName, const UMaterialInterface *Mat)
  {
    if (Mat != nullptr && Mat->GetBlendMode() == BLEND_Translucent)
    {
      return true;
    }
    const FString Combined = (SlotName + TEXT(" ") + (Mat ? Mat->GetName() : TEXT(""))).ToLower();
    return Combined.Contains(TEXT("glass")) ||
           Combined.Contains(TEXT("window")) ||
           Combined.Contains(TEXT("wheel")) ||
           Combined.Contains(TEXT("tyre")) ||
           Combined.Contains(TEXT("tire")) ||
           Combined.Contains(TEXT("caliper")) ||
           Combined.Contains(TEXT("license")) ||
           Combined.Contains(TEXT("plate")) ||
           Combined.Contains(TEXT("emissive")) ||
           Combined.Contains(TEXT("light")) ||
           Combined.Contains(TEXT("lcd"));
  }

  bool IsWheelOrAuxiliaryComponent(const UPrimitiveComponent *Comp)
  {
    if (Comp == nullptr)
    {
      return true;
    }
    const FString Lower = Comp->GetName().ToLower();
    return Lower.Contains(TEXT("wheel")) ||
           Lower.Contains(TEXT("caliper")) ||
           Lower.Contains(TEXT("collision")) ||
           Lower.Contains(TEXT("bounds")) ||
           Lower.Contains(TEXT("CarlaMirror"));
  }

  void AppendTriangleIfRearFacing(
      USceneComponent *OwnerComp,
      const FTransform &CompToActor,
      const FVector &C0, const FVector &C1, const FVector &C2,
      const FVector &CN0, const FVector &CN1, const FVector &CN2,
      bool bExplicitMirror,
      TArray<FExtractedTri> &OutTris)
  {
    const FVector P0 = CompToActor.TransformPosition(C0);
    const FVector P1 = CompToActor.TransformPosition(C1);
    const FVector P2 = CompToActor.TransformPosition(C2);

    const FVector Cross = FVector::CrossProduct(P1 - P0, P2 - P0);
    const double DoubleArea = Cross.Size();
    if (DoubleArea < 1e-4)
    {
      return;
    }

    FVector N0 = CompToActor.TransformVectorNoScale(CN0).GetSafeNormal();
    FVector N1 = CompToActor.TransformVectorNoScale(CN1).GetSafeNormal();
    FVector N2 = CompToActor.TransformVectorNoScale(CN2).GetSafeNormal();
    FVector AvgShadingN = (N0 + N1 + N2).GetSafeNormal();
    if (AvgShadingN.IsNearlyZero())
    {
      AvgShadingN = Cross / DoubleArea;
    }

    const double MinRearX = bExplicitMirror ? -0.35 : -0.55;
    if (AvgShadingN.X > MinRearX)
    {
      if (bExplicitMirror && (-AvgShadingN.X) <= MinRearX)
      {
        // Handle mirrored-scale single-sided explicit mirror slots whose imported
        // shading normal was flipped forward (+X).
        AvgShadingN = -AvgShadingN;
        N0 = -N0;
        N1 = -N1;
        N2 = -N2;
      }
      else
      {
        return;
      }
    }

    if (!bExplicitMirror && FMath::Abs(AvgShadingN.Z) > 0.45)
    {
      return;
    }

    FExtractedTri Tri;
    Tri.OwnerComp = OwnerComp;
    Tri.CompToActor = CompToActor;
    Tri.P[0] = P0;
    Tri.P[1] = P1;
    Tri.P[2] = P2;
    Tri.N[0] = N0.IsNearlyZero() ? AvgShadingN : N0;
    Tri.N[1] = N1.IsNearlyZero() ? AvgShadingN : N1;
    Tri.N[2] = N2.IsNearlyZero() ? AvgShadingN : N2;
    Tri.FaceNormal = AvgShadingN;
    Tri.Centroid = (P0 + P1 + P2) / 3.0;
    Tri.AreaCm2 = 0.5 * DoubleArea;
    Tri.bExplicitMirrorSlot = bExplicitMirror;
    OutTris.Add(Tri);
  }

  void ExtractStaticMeshComponentTriangles(
      UStaticMeshComponent *SMC,
      const FTransform &ActorTransform,
      TArray<FExtractedTri> &OutExplicitTris,
      TArray<FExtractedTri> &OutCandidateTris,
      FBox &InOutVehicleBox)
  {
    const UStaticMesh *SM = SMC ? SMC->GetStaticMesh() : nullptr;
    if (SM == nullptr)
    {
      return;
    }

    const FTransform CompToActor = SMC->GetComponentTransform().GetRelativeTransform(ActorTransform);
    const FBox LocalBox = SM->GetBoundingBox();
    if (LocalBox.IsValid)
    {
      InOutVehicleBox += LocalBox.TransformBy(CompToActor);
    }

    bool bExtractedFromRenderData = false;
    if (const FStaticMeshRenderData *RenderData = SM->GetRenderData())
    {
      if (RenderData->LODResources.Num() > 0)
      {
        const FStaticMeshLODResources &LOD = RenderData->LODResources[0];
        const FPositionVertexBuffer &PosBuf = LOD.VertexBuffers.PositionVertexBuffer;
        const FStaticMeshVertexBuffer &VertBuf = LOD.VertexBuffers.StaticMeshVertexBuffer;
        const FIndexArrayView Indices = LOD.IndexBuffer.GetArrayView();
        if (PosBuf.GetVertexData() != nullptr && PosBuf.GetNumVertices() > 0 &&
            VertBuf.GetTangentData() != nullptr && Indices.Num() >= 3)
        {
          bExtractedFromRenderData = true;
          const TArray<FStaticMaterial> &StaticMats = SM->GetStaticMaterials();
          for (int32 SecIdx = 0; SecIdx < LOD.Sections.Num(); ++SecIdx)
          {
            const FStaticMeshSection &Sec = LOD.Sections[SecIdx];
            const int32 MatIdx = Sec.MaterialIndex;
            const UMaterialInterface *Mat = SMC->GetMaterial(MatIdx);
            const FString SlotName = StaticMats.IsValidIndex(MatIdx)
                                         ? StaticMats[MatIdx].MaterialSlotName.ToString()
                                         : FString();
            const bool bExplicit = HasExplicitMirrorName(SlotName, Mat);
            if (!bExplicit && ShouldSkipNonMirrorMaterial(SlotName, Mat))
            {
              continue;
            }
            TArray<FExtractedTri> &Dest = bExplicit ? OutExplicitTris : OutCandidateTris;
            const uint32 FirstIdx = Sec.FirstIndex;
            const uint32 EndIdx = FirstIdx + Sec.NumTriangles * 3u;
            if (EndIdx > static_cast<uint32>(Indices.Num()))
            {
              continue;
            }
            for (uint32 Idx = FirstIdx; Idx + 2u < EndIdx; Idx += 3u)
            {
              const uint32 I0 = Indices[Idx + 0u];
              const uint32 I1 = Indices[Idx + 1u];
              const uint32 I2 = Indices[Idx + 2u];
              if (I0 >= PosBuf.GetNumVertices() || I1 >= PosBuf.GetNumVertices() || I2 >= PosBuf.GetNumVertices())
              {
                continue;
              }
              const FVector4f TZ0 = VertBuf.VertexTangentZ(I0);
              const FVector4f TZ1 = VertBuf.VertexTangentZ(I1);
              const FVector4f TZ2 = VertBuf.VertexTangentZ(I2);
              AppendTriangleIfRearFacing(
                  SMC, CompToActor,
                  FVector(PosBuf.VertexPosition(I0)),
                  FVector(PosBuf.VertexPosition(I1)),
                  FVector(PosBuf.VertexPosition(I2)),
                  FVector(TZ0.X, TZ0.Y, TZ0.Z),
                  FVector(TZ1.X, TZ1.Y, TZ1.Z),
                  FVector(TZ2.X, TZ2.Y, TZ2.Z),
                  bExplicit, Dest);
            }
          }
        }
      }
    }

#if WITH_EDITORONLY_DATA
    if (!bExtractedFromRenderData)
    {
      if (FMeshDescription *MD = SM->GetMeshDescription(0))
      {
        FStaticMeshConstAttributes Attrs(*MD);
        TVertexAttributesConstRef<FVector3f> Positions = Attrs.GetVertexPositions();
        TVertexInstanceAttributesConstRef<FVector3f> Normals = Attrs.GetVertexInstanceNormals();
        TPolygonGroupAttributesConstRef<FName> SlotNames = Attrs.GetPolygonGroupMaterialSlotNames();
        for (const FTriangleID TriID : MD->Triangles().GetElementIDs())
        {
          const FPolygonGroupID PGID = MD->GetTrianglePolygonGroup(TriID);
          const FName SlotFName = SlotNames.IsValid() ? SlotNames[PGID] : NAME_None;
          const int32 MatIdx = SM->GetMaterialIndexFromImportedMaterialSlotName(SlotFName);
          const UMaterialInterface *Mat = SMC->GetMaterial(MatIdx >= 0 ? MatIdx : PGID.GetValue());
          const FString SlotStr = SlotFName.ToString();
          const bool bExplicit = HasExplicitMirrorName(SlotStr, Mat);
          if (!bExplicit && ShouldSkipNonMirrorMaterial(SlotStr, Mat))
          {
            continue;
          }
          TArrayView<const FVertexInstanceID> VIs = MD->GetTriangleVertexInstances(TriID);
          if (VIs.Num() < 3)
          {
            continue;
          }
          const FVertexID V0 = MD->GetVertexInstanceVertex(VIs[0]);
          const FVertexID V1 = MD->GetVertexInstanceVertex(VIs[1]);
          const FVertexID V2 = MD->GetVertexInstanceVertex(VIs[2]);
          AppendTriangleIfRearFacing(
              SMC, CompToActor,
              FVector(Positions[V0]), FVector(Positions[V1]), FVector(Positions[V2]),
              Normals.IsValid() ? FVector(Normals[VIs[0]]) : FVector::ZeroVector,
              Normals.IsValid() ? FVector(Normals[VIs[1]]) : FVector::ZeroVector,
              Normals.IsValid() ? FVector(Normals[VIs[2]]) : FVector::ZeroVector,
              bExplicit, bExplicit ? OutExplicitTris : OutCandidateTris);
        }
      }
    }
#endif
  }

  void ExtractSkeletalMeshComponentTriangles(
      USkeletalMeshComponent *SKMC,
      const FTransform &ActorTransform,
      TArray<FExtractedTri> &OutExplicitTris,
      TArray<FExtractedTri> &OutCandidateTris,
      FBox &InOutVehicleBox)
  {
    USkeletalMesh *SK = SKMC ? SKMC->GetSkeletalMeshAsset() : nullptr;
    if (SK == nullptr)
    {
      return;
    }

    const FTransform CompToActor = SKMC->GetComponentTransform().GetRelativeTransform(ActorTransform);
    const FBox LocalBox = SK->GetBounds().GetBox();
    if (LocalBox.IsValid)
    {
      InOutVehicleBox += LocalBox.TransformBy(CompToActor);
    }

    bool bExtractedFromRenderData = false;
    if (const FSkeletalMeshRenderData *RenderData = SK->GetResourceForRendering())
    {
      if (RenderData->LODRenderData.Num() > 0)
      {
        const FSkeletalMeshLODRenderData &LOD = RenderData->LODRenderData[0];
        const FPositionVertexBuffer &PosBuf = LOD.StaticVertexBuffers.PositionVertexBuffer;
        const FStaticMeshVertexBuffer &VertBuf = LOD.StaticVertexBuffers.StaticMeshVertexBuffer;
        if (PosBuf.GetVertexData() != nullptr && PosBuf.GetNumVertices() > 0 &&
            VertBuf.GetTangentData() != nullptr && LOD.MultiSizeIndexContainer.IsIndexBufferValid())
        {
          TArray<uint32> Indices;
          LOD.MultiSizeIndexContainer.GetIndexBuffer(Indices);
          if (Indices.Num() >= 3)
          {
            bExtractedFromRenderData = true;
            const TArray<FSkeletalMaterial> &SkelMats = SK->GetMaterials();
            for (const FSkelMeshRenderSection &Sec : LOD.RenderSections)
            {
              if (Sec.bDisabled)
              {
                continue;
              }
              const int32 MatIdx = Sec.MaterialIndex;
              const UMaterialInterface *Mat = SKMC->GetMaterial(MatIdx);
              const FString SlotName = SkelMats.IsValidIndex(MatIdx)
                                           ? SkelMats[MatIdx].MaterialSlotName.ToString()
                                           : FString();
              const bool bExplicit = HasExplicitMirrorName(SlotName, Mat);
              if (!bExplicit && ShouldSkipNonMirrorMaterial(SlotName, Mat))
              {
                continue;
              }
              TArray<FExtractedTri> &Dest = bExplicit ? OutExplicitTris : OutCandidateTris;
              const uint32 FirstIdx = Sec.BaseIndex;
              const uint32 EndIdx = FirstIdx + Sec.NumTriangles * 3u;
              if (EndIdx > static_cast<uint32>(Indices.Num()))
              {
                continue;
              }
              for (uint32 Idx = FirstIdx; Idx + 2u < EndIdx; Idx += 3u)
              {
                const uint32 I0 = Indices[Idx + 0u];
                const uint32 I1 = Indices[Idx + 1u];
                const uint32 I2 = Indices[Idx + 2u];
                if (I0 >= PosBuf.GetNumVertices() || I1 >= PosBuf.GetNumVertices() || I2 >= PosBuf.GetNumVertices())
                {
                  continue;
                }
                const FVector4f TZ0 = VertBuf.VertexTangentZ(I0);
                const FVector4f TZ1 = VertBuf.VertexTangentZ(I1);
                const FVector4f TZ2 = VertBuf.VertexTangentZ(I2);
                AppendTriangleIfRearFacing(
                    SKMC, CompToActor,
                    FVector(PosBuf.VertexPosition(I0)),
                    FVector(PosBuf.VertexPosition(I1)),
                    FVector(PosBuf.VertexPosition(I2)),
                    FVector(TZ0.X, TZ0.Y, TZ0.Z),
                    FVector(TZ1.X, TZ1.Y, TZ1.Z),
                    FVector(TZ2.X, TZ2.Y, TZ2.Z),
                    bExplicit, Dest);
              }
            }
          }
        }
      }
    }

#if WITH_EDITORONLY_DATA
    if (!bExtractedFromRenderData)
    {
      if (FMeshDescription *MD = SK->GetMeshDescription(0))
      {
        FStaticMeshConstAttributes Attrs(*MD);
        TVertexAttributesConstRef<FVector3f> Positions = Attrs.GetVertexPositions();
        TVertexInstanceAttributesConstRef<FVector3f> Normals = Attrs.GetVertexInstanceNormals();
        TPolygonGroupAttributesConstRef<FName> SlotNames = Attrs.GetPolygonGroupMaterialSlotNames();
        const TArray<FSkeletalMaterial> &SkelMats = SK->GetMaterials();
        for (const FTriangleID TriID : MD->Triangles().GetElementIDs())
        {
          const FPolygonGroupID PGID = MD->GetTrianglePolygonGroup(TriID);
          const FName SlotFName = SlotNames.IsValid() ? SlotNames[PGID] : NAME_None;
          int32 MatIdx = PGID.GetValue();
          for (int32 Idx = 0; Idx < SkelMats.Num(); ++Idx)
          {
            if (SkelMats[Idx].ImportedMaterialSlotName == SlotFName ||
                SkelMats[Idx].MaterialSlotName == SlotFName)
            {
              MatIdx = Idx;
              break;
            }
          }
          const UMaterialInterface *Mat = SKMC->GetMaterial(MatIdx);
          const FString SlotStr = SlotFName.ToString();
          const bool bExplicit = HasExplicitMirrorName(SlotStr, Mat);
          if (!bExplicit && ShouldSkipNonMirrorMaterial(SlotStr, Mat))
          {
            continue;
          }
          TArrayView<const FVertexInstanceID> VIs = MD->GetTriangleVertexInstances(TriID);
          if (VIs.Num() < 3)
          {
            continue;
          }
          const FVertexID V0 = MD->GetVertexInstanceVertex(VIs[0]);
          const FVertexID V1 = MD->GetVertexInstanceVertex(VIs[1]);
          const FVertexID V2 = MD->GetVertexInstanceVertex(VIs[2]);
          AppendTriangleIfRearFacing(
              SKMC, CompToActor,
              FVector(Positions[V0]), FVector(Positions[V1]), FVector(Positions[V2]),
              Normals.IsValid() ? FVector(Normals[VIs[0]]) : FVector::ZeroVector,
              Normals.IsValid() ? FVector(Normals[VIs[1]]) : FVector::ZeroVector,
              Normals.IsValid() ? FVector(Normals[VIs[2]]) : FVector::ZeroVector,
              bExplicit, bExplicit ? OutExplicitTris : OutCandidateTris);
        }
      }
    }
#endif
  }

  FIntVector QuantizeVertexMm(const FVector &P)
  {
    // 1.5 mm grid merges split UV-seam vertices along the mirror pane.
    return FIntVector(
        FMath::RoundToInt(P.X / 0.15),
        FMath::RoundToInt(P.Y / 0.15),
        FMath::RoundToInt(P.Z / 0.15));
  }

  void BuildClusterSummary(const TArray<FExtractedTri> &Tris, FMirrorCluster &OutCluster)
  {
    OutCluster = FMirrorCluster{};
    if (Tris.IsEmpty())
    {
      return;
    }
    OutCluster.OwnerComp = Tris[0].OwnerComp;
    OutCluster.CompToActor = Tris[0].CompToActor;
    OutCluster.Tris = Tris;
    OutCluster.bExplicit = Tris[0].bExplicitMirrorSlot;
    FVector WeightedNormal = FVector::ZeroVector;
    for (const FExtractedTri &T : Tris)
    {
      OutCluster.BoundsActor += T.P[0];
      OutCluster.BoundsActor += T.P[1];
      OutCluster.BoundsActor += T.P[2];
      OutCluster.TotalAreaCm2 += T.AreaCm2;
      WeightedNormal += T.FaceNormal * T.AreaCm2;
    }
    OutCluster.AvgNormalActor = WeightedNormal.GetSafeNormal();
    if (OutCluster.AvgNormalActor.IsNearlyZero())
    {
      OutCluster.AvgNormalActor = FVector(-1.0, 0.0, 0.0);
    }
  }

  bool FindBestGeometricCluster(
      const TArray<FExtractedTri> &RegionTris,
      UCarlaVehicleMirrorSubsystem::EMirrorSlot Slot,
      FMirrorCluster &OutBest)
  {
    if (RegionTris.IsEmpty())
    {
      return false;
    }

    TMap<FIntVector, TArray<int32>> VertexToTris;
    VertexToTris.Reserve(RegionTris.Num() * 3);
    for (int32 Idx = 0; Idx < RegionTris.Num(); ++Idx)
    {
      for (int32 Corner = 0; Corner < 3; ++Corner)
      {
        VertexToTris.FindOrAdd(QuantizeVertexMm(RegionTris[Idx].P[Corner])).AddUnique(Idx);
      }
    }

    TArray<bool> Visited;
    Visited.Init(false, RegionTris.Num());
    double BestScore = -1.0;

    for (int32 SeedIdx = 0; SeedIdx < RegionTris.Num(); ++SeedIdx)
    {
      if (Visited[SeedIdx])
      {
        continue;
      }

      const FExtractedTri &Seed = RegionTris[SeedIdx];
      const FVector PlaneOrigin = Seed.Centroid;
      const FVector PlaneNormal = Seed.FaceNormal;

      TArray<int32> Queue;
      TArray<FExtractedTri> Group;
      Queue.Add(SeedIdx);
      Visited[SeedIdx] = true;

      for (int32 Head = 0; Head < Queue.Num(); ++Head)
      {
        const int32 CurIdx = Queue[Head];
        const FExtractedTri &Cur = RegionTris[CurIdx];
        Group.Add(Cur);

        for (int32 Corner = 0; Corner < 3; ++Corner)
        {
          const TArray<int32> *Adj = VertexToTris.Find(QuantizeVertexMm(Cur.P[Corner]));
          if (Adj == nullptr)
          {
            continue;
          }
          for (int32 NextIdx : *Adj)
          {
            if (Visited[NextIdx])
            {
              continue;
            }
            const FExtractedTri &Next = RegionTris[NextIdx];
            if (Next.OwnerComp != Seed.OwnerComp)
            {
              continue;
            }
            // Keep smooth coplanar/convex mirror glass while stopping at sharp
            // >22 deg bezel creases.
            if (FVector::DotProduct(Next.FaceNormal, Cur.FaceNormal) < 0.925 ||
                FVector::DotProduct(Next.FaceNormal, PlaneNormal) < 0.88)
            {
              continue;
            }
            const double PlaneDist = FMath::Abs(FVector::DotProduct(Next.Centroid - PlaneOrigin, PlaneNormal));
            if (PlaneDist > 1.2)
            {
              continue;
            }
            Visited[NextIdx] = true;
            Queue.Add(NextIdx);
          }
        }
      }

      FMirrorCluster Candidate;
      BuildClusterSummary(Group, Candidate);
      const FVector N = Candidate.AvgNormalActor;
      FVector UpRef = (FVector::UpVector - FVector::DotProduct(FVector::UpVector, N) * N).GetSafeNormal();
      if (UpRef.IsNearlyZero())
      {
        UpRef = FVector::UpVector;
      }
      FVector LatAxis = FVector::CrossProduct(UpRef, -N).GetSafeNormal();
      if (LatAxis.IsNearlyZero())
      {
        LatAxis = FVector::RightVector;
      }

      double MinN = TNumericLimits<double>::Max();
      double MaxN = TNumericLimits<double>::Lowest();
      double MinLat = TNumericLimits<double>::Max();
      double MaxLat = TNumericLimits<double>::Lowest();
      double MinVert = TNumericLimits<double>::Max();
      double MaxVert = TNumericLimits<double>::Lowest();
      for (const FExtractedTri &T : Candidate.Tris)
      {
        for (int32 K = 0; K < 3; ++K)
        {
          const double ProjN = FVector::DotProduct(T.P[K], N);
          const double ProjLat = FVector::DotProduct(T.P[K], LatAxis);
          const double ProjVert = FVector::DotProduct(T.P[K], UpRef);
          MinN = FMath::Min(MinN, ProjN);
          MaxN = FMath::Max(MaxN, ProjN);
          MinLat = FMath::Min(MinLat, ProjLat);
          MaxLat = FMath::Max(MaxLat, ProjLat);
          MinVert = FMath::Min(MinVert, ProjVert);
          MaxVert = FMath::Max(MaxVert, ProjVert);
        }
      }

      const double NormalThickness = MaxN - MinN;
      const double SpanLat = MaxLat - MinLat;
      const double SpanVert = MaxVert - MinVert;

      if (NormalThickness > 2.5)
      {
        continue;
      }

      if (Slot == UCarlaVehicleMirrorSubsystem::EMirrorSlot::Center)
      {
        if (SpanLat < 11.0 || SpanLat > 38.0 || SpanVert < 3.2 || SpanVert > 13.5 || Candidate.TotalAreaCm2 < 28.0)
        {
          continue;
        }
        const double Aspect = SpanLat / FMath::Max(SpanVert, 0.1);
        if (Aspect < 1.7 || Aspect > 6.2)
        {
          continue;
        }
        const double Score = Candidate.TotalAreaCm2 - FMath::Abs(Candidate.BoundsActor.GetCenter().Y) * 0.5;
        if (Score > BestScore)
        {
          BestScore = Score;
          OutBest = MoveTemp(Candidate);
        }
      }
      else
      {
        if (SpanLat < 6.5 || SpanLat > 32.0 || SpanVert < 5.0 || SpanVert > 30.0 || Candidate.TotalAreaCm2 < 24.0)
        {
          continue;
        }
        const double Aspect = SpanLat / FMath::Max(SpanVert, 0.1);
        if (Aspect < 0.40 || Aspect > 3.5)
        {
          continue;
        }
        const double OutermostAbsY = FMath::Abs(Candidate.BoundsActor.GetCenter().Y);
        const double Score = Candidate.TotalAreaCm2 + OutermostAbsY * 0.4;
        if (Score > BestScore)
        {
          BestScore = Score;
          OutBest = MoveTemp(Candidate);
        }
      }
    }

    return BestScore > 0.0;
  }

  bool IsHeroVehicle(const FCarlaActor *CarlaActor)
  {
    if (CarlaActor == nullptr || CarlaActor->IsDormant() ||
        CarlaActor->GetActorType() != FCarlaActor::ActorType::Vehicle)
    {
      return false;
    }
    if (const FActorInfo *Info = CarlaActor->GetActorInfo())
    {
      if (const FActorAttribute *Role = Info->Description.Variations.Find(TEXT("role_name")))
      {
        return Role->Value.Contains(TEXT("hero")) || Role->Value.Contains(TEXT("ego_vehicle"));
      }
    }
    return false;
  }
}

void UCarlaVehicleMirrorSubsystem::Initialize(FSubsystemCollectionBase &Collection)
{
    Super::Initialize(Collection);
    // Built-in two-sided Unlit material sampling "SlateUI" * "TintColorAndOpacity"
    // directly into EmissiveColor, requiring zero shader compilation at runtime.
    BaseMirrorMaterial = LoadObject<UMaterialInterface>(
        nullptr, TEXT("/Engine/EngineMaterials/Widget3DPassThrough_Opaque.Widget3DPassThrough_Opaque"));
}

void UCarlaVehicleMirrorSubsystem::Deinitialize()
{
    DestroyAllMirrorRigs();
    UnsupportedVehicles.Reset();
    BaseMirrorMaterial = nullptr;
    Super::Deinitialize();
}

bool UCarlaVehicleMirrorSubsystem::IsTickable() const
{
    const UWorld *World = GetWorld();
    return World != nullptr && World->IsGameWorld() && !IsTemplate();
}

UCarlaEpisode *UCarlaVehicleMirrorSubsystem::GetEpisode() const
{
    return UCarlaStatics::GetCurrentEpisode(GetWorld());
}

void UCarlaVehicleMirrorSubsystem::GatherObserverLocations(TArray<FVector> &OutObservers) const
{
    OutObservers.Reset();
    UWorld *World = GetWorld();
    if (World == nullptr)
    {
        return;
    }

    for (TActorIterator<ASceneCaptureSensor> It(World); It; ++It)
    {
        const ASceneCaptureSensor *Sensor = *It;
        if (IsValid(Sensor))
        {
            OutObservers.Add(Sensor->GetActorLocation());
        }
    }

    if (const UCarlaEpisode *Episode = GetEpisode())
    {
        if (const APawn *Spectator = Episode->GetSpectatorPawn())
        {
            OutObservers.Add(Spectator->GetActorLocation());
        }
    }

    for (FConstPlayerControllerIterator It = World->GetPlayerControllerIterator(); It; ++It)
    {
        if (const APlayerController *PC = It->Get())
        {
            FVector ViewLoc = FVector::ZeroVector;
            FRotator ViewRot = FRotator::ZeroRotator;
            PC->GetPlayerViewPoint(ViewLoc, ViewRot);
            if (!ViewLoc.IsNearlyZero())
            {
                OutObservers.Add(ViewLoc);
            }
        }
    }
}

void UCarlaVehicleMirrorSubsystem::Tick(float DeltaTime)
{
    if (CVarCarlaMirrorsEnable.GetValueOnGameThread() == 0)
    {
        if (VehicleRigs.Num() > 0)
        {
            DestroyAllMirrorRigs();
        }
        return;
    }

    if (BaseMirrorMaterial == nullptr)
    {
        BaseMirrorMaterial = LoadObject<UMaterialInterface>(
            nullptr, TEXT("/Engine/EngineMaterials/Widget3DPassThrough_Opaque.Widget3DPassThrough_Opaque"));
        if (BaseMirrorMaterial == nullptr)
        {
            return;
        }
    }

    UWorld *World = GetWorld();
    if (World == nullptr)
    {
        return;
    }

    TArray<FVector> Observers;
    GatherObserverLocations(Observers);

    const double ActiveDistCm = FMath::Max(1.0f, CVarCarlaMirrorsActiveDistanceM.GetValueOnGameThread()) * 100.0;
    const double ActiveDistSq = FMath::Square(ActiveDistCm);
    const int32 MaxVehicles = FMath::Clamp(CVarCarlaMirrorsMaxVehicles.GetValueOnGameThread(), 0, 16);
    if (MaxVehicles == 0)
    {
        DestroyAllMirrorRigs();
        return;
    }

    struct FCandidateVehicle
    {
        ACarlaWheeledVehicle *Vehicle = nullptr;
        bool bIsHero = false;
        double MinObserverDistSq = TNumericLimits<double>::Max();
    };

    TSet<ACarlaWheeledVehicle *> SeenVehicles;
    TArray<FCandidateVehicle> Candidates;

    if (UCarlaEpisode *Episode = GetEpisode())
    {
        for (const auto &Pair : Episode->GetActorRegistry())
        {
            FCarlaActor *CarlaActor = Pair.Value.Get();
            if (CarlaActor == nullptr || CarlaActor->IsDormant() ||
                CarlaActor->GetActorType() != FCarlaActor::ActorType::Vehicle)
            {
                continue;
            }
            ACarlaWheeledVehicle *Veh = Cast<ACarlaWheeledVehicle>(CarlaActor->GetActor());
            if (!IsValid(Veh) || UnsupportedVehicles.Contains(FObjectKey(Veh)))
            {
                continue;
            }
            SeenVehicles.Add(Veh);
            FCandidateVehicle Cand;
            Cand.Vehicle = Veh;
            Cand.bIsHero = IsHeroVehicle(CarlaActor);
            const FVector VehLoc = Veh->GetActorLocation();
            for (const FVector &Obs : Observers)
            {
                Cand.MinObserverDistSq = FMath::Min(Cand.MinObserverDistSq, FVector::DistSquared(VehLoc, Obs));
            }
            if (Cand.bIsHero || Cand.MinObserverDistSq <= ActiveDistSq)
            {
                Candidates.Add(Cand);
            }
        }
    }

    // Fallback if a vehicle was spawned outside Episode registry.
    for (TActorIterator<ACarlaWheeledVehicle> It(World); It; ++It)
    {
        ACarlaWheeledVehicle *Veh = *It;
        if (!IsValid(Veh) || SeenVehicles.Contains(Veh) || UnsupportedVehicles.Contains(FObjectKey(Veh)))
        {
            continue;
        }
        double MinDistSq = TNumericLimits<double>::Max();
        const FVector VehLoc = Veh->GetActorLocation();
        for (const FVector &Obs : Observers)
        {
            MinDistSq = FMath::Min(MinDistSq, FVector::DistSquared(VehLoc, Obs));
        }
        if (MinDistSq <= ActiveDistSq)
        {
            Candidates.Add({Veh, false, MinDistSq});
        }
    }

    Candidates.Sort([](const FCandidateVehicle &A, const FCandidateVehicle &B)
                    {
                        if (A.bIsHero != B.bIsHero)
                        {
                            return A.bIsHero;
                        }
                        return A.MinObserverDistSq < B.MinObserverDistSq;
                    });

    TSet<FObjectKey> DesiredKeys;
    for (int32 Idx = 0; Idx < FMath::Min(MaxVehicles, Candidates.Num()); ++Idx)
    {
        DesiredKeys.Add(FObjectKey(Candidates[Idx].Vehicle));
    }

    // Tear down rigs on destroyed or out-of-budget vehicles.
    TArray<FObjectKey> KeysToRemove;
    for (TPair<FObjectKey, FVehicleMirrorRig> &Pair : VehicleRigs)
    {
        if (!Pair.Value.Vehicle.IsValid() || !DesiredKeys.Contains(Pair.Key))
        {
            DestroyMirrorRig(Pair.Value);
            KeysToRemove.Add(Pair.Key);
        }
    }
    for (const FObjectKey &K : KeysToRemove)
    {
        VehicleRigs.Remove(K);
    }

    const float Brightness = FMath::Clamp(CVarCarlaMirrorsBrightness.GetValueOnGameThread(), 0.05f, 4.0f);
    const FLinearColor MirrorTint(0.88f * Brightness, 0.90f * Brightness, 0.92f * Brightness, 1.0f);

    for (int32 Idx = 0; Idx < FMath::Min(MaxVehicles, Candidates.Num()); ++Idx)
    {
        ACarlaWheeledVehicle *Veh = Candidates[Idx].Vehicle;
        const FObjectKey Key(Veh);
        FVehicleMirrorRig *Rig = VehicleRigs.Find(Key);
        if (Rig == nullptr)
        {
            FVehicleMirrorRig NewRig;
            if (!BuildMirrorRig(Veh, NewRig))
            {
                UnsupportedVehicles.Add(Key);
                continue;
            }
            Rig = &VehicleRigs.Add(Key, MoveTemp(NewRig));
        }

        if (Candidates[Idx].MinObserverDistSq > ActiveDistSq)
        {
            continue;
        }

        for (int32 SlotIdx = 0; SlotIdx < static_cast<int32>(EMirrorSlot::Count); ++SlotIdx)
        {
            FMirrorSurface &Surf = Rig->Mirrors[SlotIdx];
            if (UMaterialInstanceDynamic *MID = Surf.Material.Get())
            {
                MID->SetVectorParameterValue(TEXT("TintColorAndOpacity"), MirrorTint);
            }
            if (USceneCaptureComponent2D *Cap = Surf.Capture.Get())
            {
                Cap->CaptureScene();
            }
        }
    }
}

bool UCarlaVehicleMirrorSubsystem::BuildMirrorRig(ACarlaWheeledVehicle *Vehicle, FVehicleMirrorRig &OutRig)
{
    OutRig = FVehicleMirrorRig{};
    OutRig.Vehicle = Vehicle;
    OutRig.bBuildAttempted = true;

    if (!IsValid(Vehicle) || BaseMirrorMaterial == nullptr)
    {
        return false;
    }

    const FTransform ActorTransform = Vehicle->GetActorTransform();
    TArray<FExtractedTri> ExplicitTris;
    TArray<FExtractedTri> CandidateTris;
    FBox VehicleBox(ForceInit);
    TArray<UPrimitiveComponent *> TranslucentVehicleComps;
    UPrimitiveComponent *StencilDonor = nullptr;

    TInlineComponentArray<UPrimitiveComponent *> PrimComps(Vehicle);
    for (UPrimitiveComponent *Prim : PrimComps)
    {
        if (!IsValid(Prim))
        {
            continue;
        }
        if (StencilDonor == nullptr && Prim->bRenderCustomDepth && Prim->CustomDepthStencilValue > 0)
        {
            StencilDonor = Prim;
        }

        const int32 NumMats = Prim->GetNumMaterials();
        for (int32 MIdx = 0; MIdx < NumMats; ++MIdx)
        {
            if (const UMaterialInterface *Mat = Prim->GetMaterial(MIdx))
            {
                if (Mat->GetBlendMode() == BLEND_Translucent)
                {
                    TranslucentVehicleComps.AddUnique(Prim);
                    break;
                }
            }
        }

        if (!Prim->IsVisible() || !Prim->bRenderInMainPass || IsWheelOrAuxiliaryComponent(Prim))
        {
            continue;
        }

        if (UStaticMeshComponent *SMC = Cast<UStaticMeshComponent>(Prim))
        {
            ExtractStaticMeshComponentTriangles(SMC, ActorTransform, ExplicitTris, CandidateTris, VehicleBox);
        }
        else if (USkeletalMeshComponent *SKMC = Cast<USkeletalMeshComponent>(Prim))
        {
            ExtractSkeletalMeshComponentTriangles(SKMC, ActorTransform, ExplicitTris, CandidateTris, VehicleBox);
        }
    }

    if (!VehicleBox.IsValid)
    {
        return false;
    }

    const FVector BoxMin = VehicleBox.Min;
    const FVector BoxMax = VehicleBox.Max;
    const FVector BoxSize = VehicleBox.GetSize();
    const FVector BoxCenter = VehicleBox.GetCenter();
    const double HalfWidth = 0.5 * BoxSize.Y;
    const double Height = BoxSize.Z;
    const double Length = BoxSize.X;

    if (Length < 180.0 || BoxSize.Y < 110.0)
    {
        return false;
    }

    FMirrorCluster SlotClusters[static_cast<int32>(EMirrorSlot::Count)];
    bool bSlotValid[static_cast<int32>(EMirrorSlot::Count)] = {false, false, false};

    // Pass 1: Explicit "*mirror*" material slots (e.g. TeslaModel3UE58 M_mirror_inside_0).
    if (!ExplicitTris.IsEmpty())
    {
        TArray<FExtractedTri> Bucketed[static_cast<int32>(EMirrorSlot::Count)];
        for (const FExtractedTri &T : ExplicitTris)
        {
            if (T.Centroid.Y < BoxCenter.Y - 35.0)
            {
                Bucketed[static_cast<int32>(EMirrorSlot::Left)].Add(T);
            }
            else if (T.Centroid.Y > BoxCenter.Y + 35.0)
            {
                Bucketed[static_cast<int32>(EMirrorSlot::Right)].Add(T);
            }
            else if (T.Centroid.Z > BoxMin.Z + 0.55 * Height)
            {
                Bucketed[static_cast<int32>(EMirrorSlot::Center)].Add(T);
            }
        }

        for (int32 S = 0; S < static_cast<int32>(EMirrorSlot::Count); ++S)
        {
            if (Bucketed[S].IsEmpty())
            {
                continue;
            }
            // Filter along the mirror's own outward normal (rather than world X,
            // which would clip swept-back wing mirrors) so double-sided wafers
            // retain 100% of the driver-facing pane.
            FMirrorCluster FullBucket;
            BuildClusterSummary(Bucketed[S], FullBucket);
            const FVector OutN = FullBucket.AvgNormalActor;
            double MaxOutProj = TNumericLimits<double>::Lowest();
            for (const FExtractedTri &T : Bucketed[S])
            {
                MaxOutProj = FMath::Max(MaxOutProj, FVector::DotProduct(T.Centroid, OutN));
            }
            TArray<FExtractedTri> FrontFace;
            for (const FExtractedTri &T : Bucketed[S])
            {
                if (FVector::DotProduct(T.Centroid, OutN) >= MaxOutProj - 1.8)
                {
                    FrontFace.Add(T);
                }
            }
            if (!FrontFace.IsEmpty())
            {
                BuildClusterSummary(FrontFace, SlotClusters[S]);
                bSlotValid[S] = SlotClusters[S].TotalAreaCm2 >= 15.0;
            }
        }
    }

    // Pass 2: Coplanar rear-facing mirror pane analysis for vehicles whose mirror
    // polygons share MI_*_Interior / MI_*_Details (e.g. LincolnMKZ, DodgeCharger).
    for (int32 S = 0; S < static_cast<int32>(EMirrorSlot::Count); ++S)
    {
        if (bSlotValid[S])
        {
            continue;
        }
        const EMirrorSlot Slot = static_cast<EMirrorSlot>(S);
        TArray<FExtractedTri> RegionTris;
        for (const FExtractedTri &T : CandidateTris)
        {
            const FVector &C = T.Centroid;
            if (Slot == EMirrorSlot::Center)
            {
                if (FMath::Abs(C.Y - BoxCenter.Y) <= 0.24 * HalfWidth &&
                    C.X >= BoxCenter.X - 0.12 * Length && C.X <= BoxCenter.X + 0.34 * Length &&
                    C.Z >= BoxMin.Z + 0.66 * Height && C.Z <= BoxMin.Z + 0.95 * Height &&
                    T.FaceNormal.X < -0.78 && FMath::Abs(T.FaceNormal.Y) < 0.55)
                {
                    RegionTris.Add(T);
                }
            }
            else if (Slot == EMirrorSlot::Left)
            {
                if (C.Y >= BoxMin.Y - 2.0 && C.Y <= BoxMin.Y + 0.34 * HalfWidth &&
                    C.X >= BoxCenter.X - 0.08 * Length && C.X <= BoxCenter.X + 0.42 * Length &&
                    C.Z >= BoxMin.Z + 0.46 * Height && C.Z <= BoxMin.Z + 0.84 * Height)
                {
                    RegionTris.Add(T);
                }
            }
            else
            {
                if (C.Y >= BoxMax.Y - 0.34 * HalfWidth && C.Y <= BoxMax.Y + 2.0 &&
                    C.X >= BoxCenter.X - 0.08 * Length && C.X <= BoxCenter.X + 0.42 * Length &&
                    C.Z >= BoxMin.Z + 0.46 * Height && C.Z <= BoxMin.Z + 0.84 * Height)
                {
                    RegionTris.Add(T);
                }
            }
        }
        bSlotValid[S] = FindBestGeometricCluster(RegionTris, Slot, SlotClusters[S]);
    }

    crp::CityObjectLabel VehicleLabel = crp::CityObjectLabel::None;
    if (StencilDonor != nullptr)
    {
        VehicleLabel = ATagger::GetTagOfTaggedComponent(*StencilDonor);
    }
    if (VehicleLabel == crp::CityObjectLabel::None)
    {
        TSet<crp::CityObjectLabel> ExistingTags;
        ATagger::GetTagsOfTaggedActor(*Vehicle, ExistingTags);
        for (crp::CityObjectLabel CandidateLabel : ExistingTags)
        {
            if (CandidateLabel != crp::CityObjectLabel::None)
            {
                VehicleLabel = CandidateLabel;
                break;
            }
        }
    }
    if (VehicleLabel == crp::CityObjectLabel::None)
    {
        VehicleLabel = crp::CityObjectLabel::Car;
    }

    const float ResScale = FMath::Clamp(CVarCarlaMirrorsResolutionScale.GetValueOnGameThread(), 0.25f, 2.0f);
    const float Brightness = FMath::Clamp(CVarCarlaMirrorsBrightness.GetValueOnGameThread(), 0.05f, 4.0f);
    const FLinearColor MirrorTint(0.88f * Brightness, 0.90f * Brightness, 0.92f * Brightness, 1.0f);

    static const TCHAR *SlotLabels[3] = {TEXT("Center"), TEXT("Left"), TEXT("Right")};

    for (int32 S = 0; S < static_cast<int32>(EMirrorSlot::Count); ++S)
    {
        if (!bSlotValid[S])
        {
            continue;
        }

        const EMirrorSlot Slot = static_cast<EMirrorSlot>(S);
        const FMirrorCluster &Cluster = SlotClusters[S];
        USceneComponent *AttachParent = IsValid(Cluster.OwnerComp) ? Cluster.OwnerComp : Vehicle->GetRootComponent();
        if (AttachParent == nullptr)
        {
            continue;
        }

        const int32 RTW = FMath::Clamp(FMath::RoundToInt((Slot == EMirrorSlot::Center ? 512.0f : 384.0f) * ResScale), 128, 1024);
        const int32 RTH = FMath::Clamp(FMath::RoundToInt((Slot == EMirrorSlot::Center ? 192.0f : 256.0f) * ResScale), 64, 1024);
        const double TargetAspect = static_cast<double>(RTW) / static_cast<double>(RTH);

        FVector OutwardN = Cluster.AvgNormalActor;
        if (OutwardN.X > -0.2)
        {
            OutwardN = FVector(-1.0, 0.0, 0.0);
        }
        OutwardN.Normalize();

        FVector UpAxis = (FVector::UpVector - FVector::DotProduct(FVector::UpVector, OutwardN) * OutwardN).GetSafeNormal();
        if (UpAxis.IsNearlyZero())
        {
            UpAxis = FVector::UpVector;
        }
        if (UpAxis.Z < 0.0)
        {
            UpAxis = -UpAxis;
        }
        FVector RightAxis = FVector::CrossProduct(UpAxis, -OutwardN).GetSafeNormal();
        if (RightAxis.IsNearlyZero())
        {
            RightAxis = FVector::RightVector;
        }
        if (RightAxis.Y < 0.0)
        {
            RightAxis = -RightAxis;
        }

        const FVector CenterActor = Cluster.BoundsActor.GetCenter();
        double MinU = TNumericLimits<double>::Max();
        double MaxU = TNumericLimits<double>::Lowest();
        double MinV = TNumericLimits<double>::Max();
        double MaxV = TNumericLimits<double>::Lowest();

        for (const FExtractedTri &T : Cluster.Tris)
        {
            for (int32 K = 0; K < 3; ++K)
            {
                const FVector Rel = T.P[K] - CenterActor;
                const double UProj = FVector::DotProduct(Rel, RightAxis);
                const double VProj = FVector::DotProduct(Rel, UpAxis);
                MinU = FMath::Min(MinU, UProj);
                MaxU = FMath::Max(MaxU, UProj);
                MinV = FMath::Min(MinV, VProj);
                MaxV = FMath::Max(MaxV, VProj);
            }
        }

        double SpanU = FMath::Max(MaxU - MinU, 1.0);
        double SpanV = FMath::Max(MaxV - MinV, 1.0);
        const double MidU = 0.5 * (MinU + MaxU);
        const double MidV = 0.5 * (MinV + MaxV);
        const double MeshAspect = SpanU / SpanV;
        // Center-crop UVs so non-matching mirror aspect ratios never stretch cars.
        if (MeshAspect > TargetAspect)
        {
            SpanV = SpanU / TargetAspect;
        }
        else
        {
            SpanU = SpanV * TargetAspect;
        }

        TArray<FVector> Vertices;
        TArray<int32> Triangles;
        TArray<FVector> Normals;
        TArray<FVector2D> UVs;
        TArray<FLinearColor> Colors;
        TArray<FProcMeshTangent> Tangents;

        const int32 NumVerts = Cluster.Tris.Num() * 3;
        Vertices.Reserve(NumVerts);
        Triangles.Reserve(NumVerts);
        Normals.Reserve(NumVerts);
        UVs.Reserve(NumVerts);

        const FTransform ActorToParent = AttachParent->GetComponentTransform().GetRelativeTransform(ActorTransform).Inverse();
        const FVector CompNormal = ActorToParent.TransformVectorNoScale(OutwardN).GetSafeNormal();

        for (const FExtractedTri &T : Cluster.Tris)
        {
            const int32 BaseV = Vertices.Num();
            for (int32 K = 0; K < 3; ++K)
            {
                // Push 1.5 mm along outward rear-facing normal to prevent Z-fighting.
                const FVector PosActor = T.P[K] + OutwardN * 0.15;
                Vertices.Add(ActorToParent.TransformPosition(PosActor));
                Normals.Add(CompNormal);

                const FVector Rel = T.P[K] - CenterActor;
                const double NormU = FMath::Clamp((FVector::DotProduct(Rel, RightAxis) - MidU) / SpanU + 0.5, 0.0, 1.0);
                const double NormV = FMath::Clamp((FVector::DotProduct(Rel, UpAxis) - MidV) / SpanV + 0.5, 0.0, 1.0);
                // Flip U horizontally for true optical reflection; flip V so +Z maps to top (V=0).
                UVs.Add(FVector2D(1.0 - NormU, 1.0 - NormV));
            }
            Triangles.Add(BaseV + 0);
            Triangles.Add(BaseV + 1);
            Triangles.Add(BaseV + 2);
        }

        const FName MeshName = MakeUniqueObjectName(Vehicle, UProceduralMeshComponent::StaticClass(),
                                                    *FString::Printf(TEXT("CarlaMirrorMesh_%s"), SlotLabels[S]));
        UProceduralMeshComponent *MirrorMesh = NewObject<UProceduralMeshComponent>(Vehicle, MeshName, RF_Transient);
        MirrorMesh->SetupAttachment(AttachParent);
        MirrorMesh->SetRelativeTransform(FTransform::Identity);
        MirrorMesh->SetCollisionEnabled(ECollisionEnabled::NoCollision);
        MirrorMesh->SetCastShadow(false);
        MirrorMesh->bVisibleInRayTracing = false;
        MirrorMesh->bAffectDynamicIndirectLighting = false;
        MirrorMesh->bAffectDistanceFieldLighting = false;

        // CARLA 1.0's SegmentationSensor.usf reads CustomPrimitiveData[4..5]
        // ({ActorID, Label}), while ATagger::TagActor only visits static and
        // skeletal mesh components. Stamp both CustomPrimitiveData and
        // ComponentTags directly on the procedural mirror mesh.
        ATagger::SetStencilValue(*MirrorMesh, Vehicle->GetUniqueID(), VehicleLabel, /*bSetRenderCustomDepth=*/false);
        MirrorMesh->ComponentTags.Insert(FName(*ATagger::GetTagAsString(VehicleLabel)), 0);

        MirrorMesh->CreateMeshSection_LinearColor(0, Vertices, Triangles, Normals, UVs, Colors, Tangents, /*bCreateCollision=*/false);

        UTextureRenderTarget2D *RT = NewObject<UTextureRenderTarget2D>(Vehicle, NAME_None, RF_Transient);
        RT->RenderTargetFormat = ETextureRenderTargetFormat::RTF_RGBA16f;
        RT->ClearColor = FLinearColor::Black;
        RT->bAutoGenerateMips = false;
        RT->InitCustomFormat(RTW, RTH, PF_FloatRGBA, /*bInForceLinearGamma=*/true);
        RT->UpdateResourceImmediate(true);

        UMaterialInstanceDynamic *MID = UMaterialInstanceDynamic::Create(BaseMirrorMaterial, Vehicle);
        MID->SetTextureParameterValue(TEXT("SlateUI"), RT);
        MID->SetVectorParameterValue(TEXT("TintColorAndOpacity"), MirrorTint);
        MirrorMesh->SetMaterial(0, MID);
        MirrorMesh->RegisterComponent();

        const FName CapName = MakeUniqueObjectName(Vehicle, USceneCaptureComponent2D::StaticClass(),
                                                   *FString::Printf(TEXT("CarlaMirrorCapture_%s"), SlotLabels[S]));
        USceneCaptureComponent2D *Cap = NewObject<USceneCaptureComponent2D>(Vehicle, CapName, RF_Transient);
        USceneComponent *CapParent = (Slot == EMirrorSlot::Center) ? Vehicle->GetRootComponent() : AttachParent;
        Cap->SetupAttachment(CapParent);

        FVector CapActorLoc = CenterActor;
        FRotator CapActorRot(0.0f, 180.0f, 0.0f);
        if (Slot == EMirrorSlot::Center)
        {
            // Place at the rear window plane and hide the ego chassis so dark rear
            // glazing (Opacity=0.82), headrests, or van bulkheads never occlude it.
            CapActorLoc = FVector(BoxMin.X + 12.0, BoxCenter.Y, CenterActor.Z);
            CapActorRot = FRotator(-2.0f, 180.0f, 0.0f);
            Cap->FOVAngle = 48.0f;
            Cap->HiddenActors.Add(Vehicle);
        }
        else if (Slot == EMirrorSlot::Left)
        {
            // Override the projection near plane past recessed wing-mirror shrouds
            // (~22 cm) while keeping ego rear doors, fenders, and tires (> 50 cm).
            CapActorLoc = CenterActor + OutwardN * 2.5 + FVector(0.0, -1.5, 0.0);
            CapActorRot = FRotator(-3.0f, -168.0f, 0.0f);
            Cap->FOVAngle = 38.0f;
            Cap->bOverride_CustomNearClippingPlane = true;
            Cap->CustomNearClippingPlane = 22.0f;
            Cap->HideComponent(MirrorMesh);
            for (UPrimitiveComponent *Glass : TranslucentVehicleComps)
            {
                Cap->HideComponent(Glass);
            }
        }
        else
        {
            CapActorLoc = CenterActor + OutwardN * 2.5 + FVector(0.0, 1.5, 0.0);
            CapActorRot = FRotator(-3.0f, 168.0f, 0.0f);
            Cap->FOVAngle = 38.0f;
            Cap->bOverride_CustomNearClippingPlane = true;
            Cap->CustomNearClippingPlane = 22.0f;
            Cap->HideComponent(MirrorMesh);
            for (UPrimitiveComponent *Glass : TranslucentVehicleComps)
            {
                Cap->HideComponent(Glass);
            }
        }

        const FTransform CapWorld(ActorTransform.TransformRotation(CapActorRot.Quaternion()),
                                  ActorTransform.TransformPosition(CapActorLoc));
        Cap->TextureTarget = RT;
        Cap->CaptureSource = ESceneCaptureSource::SCS_SceneColorHDRNoAlpha;
        Cap->PrimitiveRenderMode = ESceneCapturePrimitiveRenderMode::PRM_RenderScenePrimitives;
        Cap->bCaptureEveryFrame = false;
        Cap->bCaptureOnMovement = false;
        Cap->bAlwaysPersistRenderingState = true;
        Cap->bUseRayTracingIfEnabled = false;
        Cap->ShowFlags.SetMotionBlur(false);
        Cap->ShowFlags.SetLumenReflections(false);
        Cap->RegisterComponent();
        Cap->SetWorldTransform(CapWorld);

        OutRig.Mirrors[S].Mesh = MirrorMesh;
        OutRig.Mirrors[S].Capture = Cap;
        OutRig.Mirrors[S].RenderTarget = RT;
        OutRig.Mirrors[S].Material = MID;
        OutRig.Mirrors[S].Width = RTW;
        OutRig.Mirrors[S].Height = RTH;
        ++OutRig.ActiveMirrorCount;
    }

    if (OutRig.ActiveMirrorCount > 0)
    {
#if WITH_EDITOR
        if (GShaderCompilingManager != nullptr && GShaderCompilingManager->IsCompiling())
        {
            GShaderCompilingManager->FinishAllCompilation();
        }
#endif

        UE_LOG(LogCarlaCitySample, Log,
               TEXT("CarlaMirrors: attached %d/3 live mirror(s) to %s (center=%d left=%d right=%d)"),
               OutRig.ActiveMirrorCount,
               *Vehicle->GetName(),
               bSlotValid[0] ? 1 : 0,
               bSlotValid[1] ? 1 : 0,
               bSlotValid[2] ? 1 : 0);
        return true;
    }

    return false;
}

void UCarlaVehicleMirrorSubsystem::DestroyMirrorRig(FVehicleMirrorRig &Rig)
{
    for (int32 S = 0; S < static_cast<int32>(EMirrorSlot::Count); ++S)
    {
        FMirrorSurface &Surf = Rig.Mirrors[S];
        if (USceneCaptureComponent2D *Cap = Surf.Capture.Get())
        {
            Cap->TextureTarget = nullptr;
            Cap->DestroyComponent();
        }
        if (UProceduralMeshComponent *Mesh = Surf.Mesh.Get())
        {
            Mesh->DestroyComponent();
        }
        Surf = FMirrorSurface{};
    }
    Rig.ActiveMirrorCount = 0;
}

void UCarlaVehicleMirrorSubsystem::DestroyAllMirrorRigs()
{
    for (TPair<FObjectKey, FVehicleMirrorRig> &Pair : VehicleRigs)
    {
        DestroyMirrorRig(Pair.Value);
    }
    VehicleRigs.Reset();
}
