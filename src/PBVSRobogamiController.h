#pragma once

#include <mc_control/mc_controller.h>
#include <mc_control/fsm/Controller.h>
#include <mc_tasks/TransformTask.h>

#include "api.h"

#include <string>
#include <vector>

struct PBVSRobogamiController_DLLAPI PBVSRobogamiController : public mc_control::fsm::Controller
{
  PBVSRobogamiController(mc_rbdyn::RobotModulePtr rm, double dt, const mc_rtc::Configuration & config);

  bool run() override;

  void reset(const mc_control::ControllerResetData & reset_data) override;

  /** Controller-wide task for torso's pose */
  std::shared_ptr<mc_tasks::TransformTask> torsoTask() const { return torsoTask_; }

private:
  /** Names of the robogami modules, in chain order: {"robogami_1", ..., "robogami_<numModules>"} */
  std::vector<std::string> moduleNames_;

  std::shared_ptr<mc_tasks::TransformTask> torsoTask_;
};
