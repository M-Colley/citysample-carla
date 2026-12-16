// Copyright (c) 2026 City Sample -> CARLA.
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#pragma once

#include "CoreMinimal.h"

struct FZoneGraphStorage;

namespace CarlaZoneGraphLaneGeometry
{
    bool CanReplace(const FZoneGraphStorage &Storage, const TMap<int32, TArray<FVector>> &Paths);

    // Apply lane geometry before Mass starts processing the graph. Keep the
    // lane indices, links, and zone bounds used by the spatial index.
    void Replace(FZoneGraphStorage &Storage, const TMap<int32, TArray<FVector>> &Paths);
}
