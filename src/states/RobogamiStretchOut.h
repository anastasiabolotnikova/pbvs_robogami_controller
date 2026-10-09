#pragma once

#include <mc_control/CompletionCriteria.h>
#include <mc_control/fsm/State.h>
#include <mc_tasks/PostureTask.h>

struct RobogamiStretchOut : mc_control::fsm::State
{
  void configure(const mc_rtc::Configuration & config) override;

  void start(mc_control::fsm::Controller & ctl) override;

  bool run(mc_control::fsm::Controller & ctl) override;

  void teardown(mc_control::fsm::Controller & ctl) override;

private:
  double legTarget_ = 1.0;
  mc_rtc::Configuration completionConfig_;

  std::vector<std::shared_ptr<mc_tasks::PostureTask>> postureTasks_;
  std::vector<mc_control::CompletionCriteria> completion_;
};
