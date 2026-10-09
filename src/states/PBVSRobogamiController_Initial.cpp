#include "PBVSRobogamiController_Initial.h"

#include "../PBVSRobogamiController.h"

void PBVSRobogamiController_Initial::configure(const mc_rtc::Configuration & config)
{
}

void PBVSRobogamiController_Initial::start(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<PBVSRobogamiController &>(ctl_);
}

bool PBVSRobogamiController_Initial::run(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<PBVSRobogamiController &>(ctl_);
  output("OK");
  return true;
}

void PBVSRobogamiController_Initial::teardown(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<PBVSRobogamiController &>(ctl_);
}

EXPORT_SINGLE_STATE("PBVSRobogamiController_Initial", PBVSRobogamiController_Initial)
