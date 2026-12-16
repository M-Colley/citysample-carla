// Copyright (c) 2026 City Sample -> CARLA.
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#pragma once

#include "Subsystems/WorldSubsystem.h"
#include "CarlaZoneGraphOverridesSubsystem.generated.h"

UCLASS()
class UCarlaZoneGraphOverridesSubsystem : public UWorldSubsystem
{
    GENERATED_BODY()

public:
    virtual void OnWorldBeginPlay(UWorld &World) override;
};
