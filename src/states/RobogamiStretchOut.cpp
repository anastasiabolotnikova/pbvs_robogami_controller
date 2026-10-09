#include "RobogamiStretchOut.h"

#include <mc_control/fsm/Controller.h>

void RobogamiStretchOut::configure(const mc_rtc::Configuration & config)
{
  config("legTarget", legTarget_);
  if(config.has("completion")) { completionConfig_ = config("completion"); }
}

void RobogamiStretchOut::start(mc_control::fsm::Controller & ctl)
{
  int numModules = ctl.config()("numModules", 3);
  std::map<std::string, std::vector<double>> target{{"l1", {legTarget_}}, {"l2", {legTarget_}}, {"l3", {legTarget_}}};
  for(int i = 1; i <= numModules; ++i)
  {
    std::string name = "robogami_" + std::to_string(i);
    auto postureTask = ctl.getPostureTask(name);
    if(!postureTask)
    {
      mc_rtc::log::error_and_throw("[{}] No posture task for {}, is numModules consistent with the controller?",
                                   this->name(), name);
    }
    postureTask->target(target);
    postureTasks_.push_back(postureTask);
    completion_.emplace_back();
    completion_.back().configure(*postureTask, ctl.solver().dt(), completionConfig_);
  }
}

bool RobogamiStretchOut::run(mc_control::fsm::Controller &)
{
  for(size_t i = 0; i < postureTasks_.size(); ++i)
  {
    if(!completion_[i].completed(*postureTasks_[i])) { return false; }
  }
  output("OK");
  return true;
}

void RobogamiStretchOut::teardown(mc_control::fsm::Controller &) {}

EXPORT_SINGLE_STATE("RobogamiStretchOut", RobogamiStretchOut)
