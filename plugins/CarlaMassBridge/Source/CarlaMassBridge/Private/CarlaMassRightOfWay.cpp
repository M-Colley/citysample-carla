// Copyright (c) 2026 City Sample -> CARLA.
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#include "CarlaMassRightOfWay.h"

#include "MassTrafficTypes.h"
#include "ZoneGraphTypes.h"

namespace CarlaRightOfWay
{
namespace
{
// Two lane centrelines closer than this collide: two 2 m wide cars plus
// 0.5 m of clearance.
constexpr float kConflictCentrelineDistance = 250.0f;
constexpr float kConflictSampleStep = 50.0f;

float LaneLength(const FZoneGraphStorage &Storage, int32 LaneIndex)
{
    return Storage.LanePointProgressions[Storage.Lanes[LaneIndex].PointsEnd - 1];
}

/// Calls Emit(Position, UnitTangent2D, LaneDistance) at uniform spacing of at
/// most Step from lane distance D0 to D1, both included.
template <typename FEmit>
void ForEachLaneSample(const FZoneGraphStorage &Storage, int32 LaneIndex, float D0, float D1,
                       float Step, FEmit &&Emit)
{
    const FZoneLaneData &Lane = Storage.Lanes[LaneIndex];
    const int32 Begin = Lane.PointsBegin;
    const int32 End = Lane.PointsEnd;
    if (End - Begin < 2 || D1 < D0)
    {
        return;
    }
    const int32 N = FMath::Max(1, FMath::CeilToInt((D1 - D0) / Step));
    int32 Seg = Begin;
    for (int32 K = 0; K <= N; ++K)
    {
        const float D = D0 + (D1 - D0) * static_cast<float>(K) / static_cast<float>(N);
        while (Seg + 2 < End && Storage.LanePointProgressions[Seg + 1] < D)
        {
            ++Seg;
        }
        const float P0 = Storage.LanePointProgressions[Seg];
        const float P1 = Storage.LanePointProgressions[Seg + 1];
        const float Alpha = (P1 > P0) ? FMath::Clamp((D - P0) / (P1 - P0), 0.0f, 1.0f) : 0.0f;
        const FVector &X0 = Storage.LanePoints[Seg];
        const FVector &X1 = Storage.LanePoints[Seg + 1];
        FVector2D T(X1.X - X0.X, X1.Y - X0.Y);
        if (!T.Normalize())
        {
            const FVector &Tan = Storage.LaneTangentVectors[Seg];
            T = FVector2D(Tan.X, Tan.Y);
            if (!T.Normalize())
            {
                T = FVector2D(1.0, 0.0);
            }
        }
        Emit(FMath::Lerp(X0, X1, Alpha), T, D);
    }
}

/// Times t at which |X0 + V t| <= Half. Returns false if never.
bool SolveAbsWithin(double X0, double V, double Half, double &OutT0, double &OutT1)
{
    if (FMath::Abs(V) < 1e-3)
    {
        OutT0 = -1e9;
        OutT1 = 1e9;
        return FMath::Abs(X0) <= Half;
    }
    const double A = (-Half - X0) / V;
    const double B = (Half - X0) / V;
    OutT0 = FMath::Min(A, B);
    OutT1 = FMath::Max(A, B);
    return true;
}

/// Times t at which Lo <= X0 + V t <= Hi. Returns false if never.
bool SolveWithin(double X0, double V, double Lo, double Hi, double &OutT0, double &OutT1)
{
    if (FMath::Abs(V) < 1e-3)
    {
        OutT0 = -1e9;
        OutT1 = 1e9;
        return X0 >= Lo && X0 <= Hi;
    }
    const double A = (Lo - X0) / V;
    const double B = (Hi - X0) / V;
    OutT0 = FMath::Min(A, B);
    OutT1 = FMath::Max(A, B);
    return true;
}
} // namespace

float TimeToTravel(float Distance, float Speed, float Accel, float MaxSpeed)
{
    if (Distance <= 0.0f)
    {
        return 0.0f;
    }
    const float V0 = FMath::Max(0.0f, Speed);
    const float VMax = FMath::Max(MaxSpeed, 100.0f);
    const float A = FMath::Max(Accel, 1.0f);
    if (V0 >= VMax)
    {
        return Distance / V0;
    }
    const float DAccel = (VMax * VMax - V0 * V0) / (2.0f * A);
    if (Distance <= DAccel)
    {
        return (-V0 + FMath::Sqrt(V0 * V0 + 2.0f * A * Distance)) / A;
    }
    return (VMax - V0) / A + (Distance - DAccel) / VMax;
}

bool BoxesOverlap(const FVector2D &CA, const FVector2D &FA, float LA, float WA,
                  const FVector2D &CB, const FVector2D &FB, float LB, float WB)
{
    const FVector2D NA(-FA.Y, FA.X);
    const FVector2D NB(-FB.Y, FB.X);
    const FVector2D D = CB - CA;
    const FVector2D Axes[4] = {FA, NA, FB, NB};
    for (const FVector2D &Axis : Axes)
    {
        const double RA = LA * FMath::Abs(FA | Axis) + WA * FMath::Abs(NA | Axis);
        const double RB = LB * FMath::Abs(FB | Axis) + WB * FMath::Abs(NB | Axis);
        if (FMath::Abs(D | Axis) > RA + RB)
        {
            return false;
        }
    }
    return true;
}

void BuildPath(const FZoneGraphStorage &Storage,
               const FMassTrafficZoneGraphData &TrafficData,
               int32 LaneIndex, float DistAlong,
               const FZoneGraphTrafficLaneData *NextLane,
               float MaxS, float Step, const FVector2D &ActualPos, FPath &Out)
{
    Out.Samples.Reset();
    Out.Spans.Reset();
    Out.Bounds = FBox2D(ForceInit);
    if (!Storage.Lanes.IsValidIndex(LaneIndex))
    {
        return;
    }

    float SAtLaneStart = -DistAlong;
    float D0 = FMath::Max(0.0f, DistAlong);
    const FZoneGraphTrafficLaneData *LaneData = TrafficData.GetTrafficLaneData(LaneIndex);
    FVector2D Offset0 = FVector2D::ZeroVector;
    bool bFirst = true;

    for (int32 Hop = 0; Hop < 3 && Storage.Lanes.IsValidIndex(LaneIndex); ++Hop)
    {
        const float Len = LaneLength(Storage, LaneIndex);
        const float D1 = FMath::Min(Len, MaxS - SAtLaneStart);
        if (D1 > D0)
        {
            Out.Spans.Add(FPathSpan{LaneData, LaneIndex, SAtLaneStart});
            ForEachLaneSample(Storage, LaneIndex, D0, D1, Step,
                [&](const FVector &X, const FVector2D &T, float D)
                {
                    FVector2D P(X.X, X.Y);
                    const float S = SAtLaneStart + D;
                    if (bFirst)
                    {
                        // A lane change moves the lane location to the target lane at
                        // once and blends the body across. Start the path at the body.
                        Offset0 = ActualPos - P;
                        if (Offset0.SizeSquared() > FMath::Square(800.0))
                        {
                            Offset0 = FVector2D::ZeroVector;
                        }
                        bFirst = false;
                    }
                    if (Out.Samples.Num() > 0 && S <= Out.Samples.Last().S + 1.0f)
                    {
                        return;
                    }
                    P += Offset0 * FMath::Clamp(1.0f - S / 2000.0f, 0.0f, 1.0f);
                    Out.Samples.Add(FPathSample{P, T, S});
                    Out.Bounds += P;
                });
        }
        if (SAtLaneStart + Len >= MaxS)
        {
            break;
        }
        const FZoneGraphTrafficLaneData *Following =
            (Hop == 0) ? NextLane
                       : ((LaneData != nullptr && LaneData->NextLanes.Num() == 1) ? LaneData->NextLanes[0]
                                                                                  : nullptr);
        if (Following == nullptr)
        {
            break;
        }
        SAtLaneStart += Len;
        D0 = 0.0f;
        LaneData = Following;
        LaneIndex = Following->LaneHandle.Index;
    }
}

bool FirstStaticOverlap(const FPath &Path, float HalfLen, float HalfWid,
                        const FAgent &Agent, float &OutS)
{
    const double Reach = HalfLen + HalfWid + Agent.HalfLen + Agent.HalfWid;
    auto Overlaps = [&](const FVector2D &P, const FVector2D &T)
    {
        return BoxesOverlap(P, T, HalfLen, HalfWid, Agent.Pos, Agent.Fwd, Agent.HalfLen, Agent.HalfWid);
    };
    const int32 Num = Path.Samples.Num();
    for (int32 K = 0; K < Num; ++K)
    {
        const FPathSample &Sample = Path.Samples[K];
        if (FVector2D::DistSquared(Sample.P, Agent.Pos) > Reach * Reach || !Overlaps(Sample.P, Sample.T))
        {
            continue;
        }
        if (K == 0)
        {
            OutS = Sample.S;
            return true;
        }
        // The previous sample is clear: bisect for the first contact between them.
        const FPathSample &Prev = Path.Samples[K - 1];
        float Lo = 0.0f;
        float Hi = 1.0f;
        for (int32 It = 0; It < 5; ++It)
        {
            const float Mid = 0.5f * (Lo + Hi);
            FVector2D T = FMath::Lerp(Prev.T, Sample.T, Mid);
            if (!T.Normalize())
            {
                T = Sample.T;
            }
            if (Overlaps(FMath::Lerp(Prev.P, Sample.P, Mid), T))
            {
                Hi = Mid;
            }
            else
            {
                Lo = Mid;
            }
        }
        OutS = FMath::Lerp(Prev.S, Sample.S, Hi);
        return true;
    }
    return false;
}

void PredictOccupancy(const FPath &Path, const FAgent &Agent, float CorridorHalfWidth,
                      float Horizon, FOccupancy &Out)
{
    Out.Reset();
    const int32 Num = Path.Samples.Num();
    if (Num < 2 || Agent.Speed < 1.0f)
    {
        return;
    }
    // Straight movers in one piece; turning vehicles as 0.5 s chords of an arc
    // whose heading change is capped at 90 degrees (a turn ends).
    const bool bTurning = FMath::Abs(Agent.YawRate) > 0.03f;
    const float Piece = bTurning ? 0.5f : Horizon;
    const double Heading0 = FMath::Atan2(Agent.Fwd.Y, Agent.Fwd.X);
    const double VelHeading0 = FMath::Atan2(Agent.Vel.Y, Agent.Vel.X);
    const double Ext = Agent.HalfLen + Agent.HalfWid + CorridorHalfWidth;

    TArray<FVector2D, TInlineAllocator<96>> Window; // per segment: (first, last) time
    Window.Init(FVector2D(1e9, -1e9), Num - 1);
    FVector2D P = Agent.Pos;
    for (float TStart = 0.0f; TStart < Horizon - 1e-3f; TStart += Piece)
    {
        const float Dt = FMath::Min(Piece, Horizon - TStart);
        FVector2D Fwd = Agent.Fwd;
        FVector2D Vel = Agent.Vel;
        if (bTurning)
        {
            const double Turn = FMath::Clamp(static_cast<double>(Agent.YawRate) * (TStart + 0.5 * Dt),
                                             -UE_DOUBLE_HALF_PI, UE_DOUBLE_HALF_PI);
            Fwd = FVector2D(FMath::Cos(Heading0 + Turn), FMath::Sin(Heading0 + Turn));
            Vel = Agent.Speed * FVector2D(FMath::Cos(VelHeading0 + Turn), FMath::Sin(VelHeading0 + Turn));
        }
        FBox2D Swept(ForceInit);
        Swept += P;
        Swept += P + Vel * Dt;
        Swept = Swept.ExpandBy(Ext + 150.0);

        for (int32 K = 0; K + 1 < Num; ++K)
        {
            const FPathSample &A = Path.Samples[K];
            const FPathSample &B = Path.Samples[K + 1];
            if (!Swept.IsInsideOrOn(A.P))
            {
                continue;
            }
            const FVector2D N(-A.T.Y, A.T.X);
            const double SegLen = B.S - A.S;
            const FVector2D R0 = P - A.P;
            const double Cos = FMath::Abs(Fwd | A.T);
            const double Sin = FMath::Abs(Fwd ^ A.T);
            const double ExtLat = Sin * Agent.HalfLen + Cos * Agent.HalfWid;
            const double ExtLong = Cos * Agent.HalfLen + Sin * Agent.HalfWid;
            double T0, T1, T2, T3;
            if (!SolveAbsWithin(R0 | N, Vel | N, CorridorHalfWidth + ExtLat, T0, T1) ||
                !SolveWithin(R0 | A.T, Vel | A.T, -ExtLong, SegLen + ExtLong, T2, T3))
            {
                continue;
            }
            const double Lo = FMath::Max3(0.0, T0, T2);
            const double Hi = FMath::Min3(static_cast<double>(Dt), T1, T3);
            if (Lo <= Hi)
            {
                Window[K].X = FMath::Min(Window[K].X, TStart + Lo);
                Window[K].Y = FMath::Max(Window[K].Y, TStart + Hi);
            }
        }
        P += Vel * Dt;
    }
    for (int32 K = 0; K + 1 < Num; ++K)
    {
        if (Window[K].X <= Window[K].Y)
        {
            Out.Add(FSegmentOccupancy{Path.Samples[K].S, Path.Samples[K + 1].S,
                                      static_cast<float>(Window[K].X), static_cast<float>(Window[K].Y)});
        }
    }
}

const TArray<FLaneConflict> &FConflictCache::Get(const FZoneGraphStorage &Storage,
                                                 const FMassTrafficZoneGraphData &TrafficData,
                                                 int32 LaneA)
{
    const uint64 Key = (static_cast<uint64>(TrafficData.DataHandle.Index) << 48) |
                       (static_cast<uint64>(TrafficData.DataHandle.Generation) << 32) |
                       static_cast<uint32>(LaneA);
    if (const TArray<FLaneConflict> *Found = Rows.Find(Key))
    {
        return *Found;
    }
    TArray<FLaneConflict> Row;
    if (Storage.Lanes.IsValidIndex(LaneA) && Storage.Zones.IsValidIndex(Storage.Lanes[LaneA].ZoneIndex))
    {
        auto Sample = [&Storage](int32 Lane, TArray<FVector2D> &Out)
        {
            Out.Reset();
            ForEachLaneSample(Storage, Lane, 0.0f, LaneLength(Storage, Lane), kConflictSampleStep,
                              [&Out](const FVector &X, const FVector2D &, float)
                              { Out.Add(FVector2D(X.X, X.Y)); });
        };
        TArray<FVector2D> PA, PB;
        Sample(LaneA, PA);
        const float LenA = LaneLength(Storage, LaneA);
        const double W2 = FMath::Square(kConflictCentrelineDistance);
        if (PA.Num() >= 2)
        {
            const FBox2D BoxA = FBox2D(PA).ExpandBy(kConflictCentrelineDistance);
            const FZoneData &Zone = Storage.Zones[Storage.Lanes[LaneA].ZoneIndex];
            for (int32 LaneB = Zone.LanesBegin; LaneB < Zone.LanesEnd; ++LaneB)
            {
                const FZoneGraphTrafficLaneData *B =
                    (LaneB != LaneA && TrafficData.TrafficLaneDataLookup.IsValidIndex(LaneB))
                        ? TrafficData.GetTrafficLaneData(LaneB) : nullptr;
                if (B == nullptr || !B->ConstData.bIsIntersectionLane)
                {
                    continue;
                }
                Sample(LaneB, PB);
                // Lanes leaving the same approach lane are already ordered by
                // MassTraffic's car following.
                if (PB.Num() < 2 || FVector2D::DistSquared(PA[0], PB[0]) < FMath::Square(100.0) ||
                    !BoxA.Intersect(FBox2D(PB)))
                {
                    continue;
                }
                int32 AIn = INDEX_NONE, AOut = INDEX_NONE, BIn = INDEX_NONE, BOut = INDEX_NONE;
                for (int32 I = 0; I < PA.Num(); ++I)
                {
                    for (int32 J = 0; J < PB.Num(); ++J)
                    {
                        if (FVector2D::DistSquared(PA[I], PB[J]) < W2)
                        {
                            AIn = (AIn == INDEX_NONE) ? I : FMath::Min(AIn, I);
                            AOut = FMath::Max(AOut, I);
                            BIn = (BIn == INDEX_NONE) ? J : FMath::Min(BIn, J);
                            BOut = FMath::Max(BOut, J);
                        }
                    }
                }
                if (AIn == INDEX_NONE)
                {
                    continue;
                }
                const float LenB = LaneLength(Storage, LaneB);
                const float StepA = LenA / static_cast<float>(PA.Num() - 1);
                const float StepB = LenB / static_cast<float>(PB.Num() - 1);
                FLaneConflict C;
                C.OtherLane = LaneB;
                C.AIn = StepA * AIn;
                C.AOut = StepA * AOut;
                C.BIn = StepB * BIn;
                C.BOut = StepB * BOut;
                C.bMerge = FVector2D::DistSquared(PA.Last(), PB.Last()) < FMath::Square(100.0);
                Row.Add(C);
            }
        }
    }
    return Rows.Add(Key, MoveTemp(Row));
}
} // namespace CarlaRightOfWay
