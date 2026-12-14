// Copyright (c) 2026 City Sample -> CARLA.
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#include "CarlaCitySampleLog.h"
#include "HAL/IConsoleManager.h"
#include "Modules/ModuleManager.h"

DEFINE_LOG_CATEGORY(LogCarlaCitySample);

namespace
{
  // MassTraffic runs its vehicle processors only on chunks whose tick flag is set.
  // With UE 5.8's Mass processing queue, those processors moved vehicles in frames
  // in which the processors before and after them in the same phase read the
  // vehicles' chunks as not ticking (UCarlaMassVariableTickProcessor), and
  // Small_City_LVL ran at 37-40 Hz against 52-53 Hz without the queue. The value is
  // set at project-setting priority: an ini, command-line or console value wins.
  // The queue is configured when a world's Mass phases start, so set it at startup:
  // -ini:Engine:[ConsoleVariables]:mass.UseProcessingQueue=1
  class FCarlaMassBridgeModule : public FDefaultModuleImpl
  {
  public:
      virtual void StartupModule() override
      {
          IConsoleVariable *Queue = IConsoleManager::Get().FindConsoleVariable(TEXT("mass.UseProcessingQueue"));
          if (Queue == nullptr)
          {
              UE_LOG(LogCarlaCitySample, Warning,
                     TEXT("CarlaMassBridge: mass.UseProcessingQueue not found; MassTraffic's reduced-rate "
                          "vehicle ticks may not match carla.MassBridge.VariableTickFix"));
          }
          else
          {
              Queue->Set(false, ECVF_SetByProjectSetting);
              UE_LOG(LogCarlaCitySample, Log, TEXT("CarlaMassBridge: mass.UseProcessingQueue %d"),
                     Queue->GetBool() ? 1 : 0);
          }

          // UE 5.8's BaseScalability.ini sets r.DistanceFieldAO=1 in
          // [GlobalIlluminationQuality@1..Cine], overriding CARLA's
          // r.DistanceFieldAO=0 in [ShadowQuality@0..3]. When Mesh Distance
          // Fields remain enabled alongside HWRT for Lumen off-screen fallback,
          // legacy DFAO double-occludes sky lighting under static-mesh vehicle
          // instances whose coarse SDF reaches the road plane and smears a
          // multi-frame black history trail behind moving vehicles. Setting 0
          // at ECVF_SetByProjectSetting beats scalability while letting ini
          // [SystemSettings], command-line, and console overrides win.
          if (IConsoleVariable *Dfao = IConsoleManager::Get().FindConsoleVariable(TEXT("r.DistanceFieldAO")))
          {
              Dfao->Set(0, ECVF_SetByProjectSetting);
              UE_LOG(LogCarlaCitySample, Log, TEXT("CarlaMassBridge: r.DistanceFieldAO %d"),
                     Dfao->GetInt());
          }
      }
  };
}

// Every UE module needs this. Without it the DLL loads and then the module
// manager reports "could not be initialized successfully after it was loaded"
// and the process aborts during plugin startup - the module has no
// IModuleInterface to hand back.
IMPLEMENT_MODULE(FCarlaMassBridgeModule, CarlaMassBridge)
