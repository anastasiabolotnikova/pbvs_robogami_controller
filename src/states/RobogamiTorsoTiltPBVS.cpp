#include "RobogamiTorsoTiltPBVS.h"

#include "../PBVSRobogamiController.h"

using Color = mc_rtc::gui::Color;

void RobogamiTorsoTiltPBVS::configure(const mc_rtc::Configuration & config)
{
  // Read in the config
  config("eeRobot", eeRobot_);
  config("eeFrame", eeFrame_);
  config("rosTopic", rosTopicTorso_);
  config("rosTopicEE", rosTopicEE_);
  config("rosRate", rosRate_);
  config("eeStiffness", eeStiffness_);
  config("eeWeight", eeWeight_);
  config("torsoFilterSize", torsoFilterSize_);
  config("eeFilterSize", eeFilterSize_);
  config("viconTimeout", viconTimeout_);
  config("plotTorso", plotTorso_);
  config("plotEE", plotEE_);
}

void RobogamiTorsoTiltPBVS::start(mc_control::fsm::Controller & ctl)
{
  if(rosTopicTorso_.empty() || rosTopicEE_.empty())
  {
    mc_rtc::log::error_and_throw("[{}] rosTopic and rosTopicEE configuration entries are required", name());
  }

  if(eeRobot_.empty())
  {
    int numModules = ctl.config()("numModules", 3);
    eeRobot_ = "robogami_" + std::to_string(numModules);
  }

  node_ = mc_rtc::ROSBridge::get_node_handle();
  if(!node_)
  {
    mc_rtc::log::error_and_throw("[{}] No ROS2 node available, is ROS2 support enabled in mc_rtc?", name());
  }

  // Setup pose filters
  filterTorso_.resize(torsoFilterSize_);
  filterEE_.resize(eeFilterSize_);

  // Get access to the global torso pose task
  torsoTask_ = static_cast<PBVSRobogamiController &>(ctl).torsoTask();
  // Get the current torso task target, set initial torso pose values
  torso_ = torsoRaw_ = torsoTask_->target();

  // Tilt-compensation end-effector task
  eeFramePtr_ = &ctl.robot(eeRobot_).frame(eeFrame_);
  eeTask_ = std::make_shared<mc_tasks::PositionBasedVisServoTask>(*eeFramePtr_, sva::PTransformd::Identity(),
                                                                   eeStiffness_, eeWeight_);
  eeTask_->dimWeight((Eigen::Vector6d() << 1, 1, 0, 0, 0, 0).finished());
  ctl.solver().addTask(eeTask_);

  // Start ROS thread
  rosThread_ = std::thread(std::bind(&RobogamiTorsoTiltPBVS::monitorROS, this));
  mc_rtc::log::info("[{}] ROS thread started", name());

  // Add visual elements to RViz
  ctl.gui()->addElement(
      {name(), "Frames"}, mc_rtc::gui::Transform("torso", [this]() { return torso_; }),
      mc_rtc::gui::Transform("torso_raw", [this]() { return torsoRaw_; }),
      mc_rtc::gui::Transform("ee", [this]() { return ee_; }), mc_rtc::gui::Transform("ee_raw", [this]() { return eeRaw_; }));

  // End-effector task frame GUI elements
  ctl.gui()->addElement(
      {name(), "Frames"},
      mc_rtc::gui::Transform(
          "ee_target", [this]() { return ee_.inv() * eeFramePtr_->position(); },
          [this](const sva::PTransformd & target)
          {
            ee_ = eeFramePtr_->position() * target.inv();
            eeTask_->error(ee_);
          }),
      mc_rtc::gui::Transform("ee_pose", [this]() { return eeFramePtr_->position(); }));

  // Add relevant log entries
  auto getRPYDeg = [](const sva::PTransformd & t) -> Eigen::Vector3d
  { return mc_rbdyn::rpyFromMat(t.rotation()) * 180.0 / mc_rtc::constants::PI; };

  ctl.logger().addLogEntry(name() + "_torso_filt_rpy", [this, getRPYDeg]() -> Eigen::Vector3d { return getRPYDeg(torso_); });
  ctl.logger().addLogEntry(name() + "_torso_raw_rpy", [this, getRPYDeg]() -> Eigen::Vector3d { return getRPYDeg(torsoRaw_); });
  ctl.logger().addLogEntry(name() + "_ee_filt_rpy", [this, getRPYDeg]() -> Eigen::Vector3d { return getRPYDeg(ee_); });
  ctl.logger().addLogEntry(name() + "_ee_raw_rpy", [this, getRPYDeg]() -> Eigen::Vector3d { return getRPYDeg(eeRaw_); });

  // Setup data plot
  if(plotEE_)
  {
    ctl.gui()->addPlot("EE tilt", mc_rtc::gui::plot::X("Time (s)", [this]() { return stateTime_; }),
                        mc_rtc::gui::plot::Y(
                            "EE Rot X", [this, getRPYDeg]() { return getRPYDeg(ee_)[0]; }, Color::Red),
                        mc_rtc::gui::plot::Y(
                            "EE Rot Y", [this, getRPYDeg]() { return getRPYDeg(ee_)[1]; }, Color::Green),
                        mc_rtc::gui::plot::Y(
                            "Model EE Rot X", [this, getRPYDeg]() { return getRPYDeg(eeFramePtr_->position())[0]; },
                            Color(1, 0.6, 0.6, 1)),
                        mc_rtc::gui::plot::Y(
                            "Model EE Rot Y", [this, getRPYDeg]() { return getRPYDeg(eeFramePtr_->position())[1]; },
                            Color(0.6, 1, 0.6, 1)));
  }

  if(plotTorso_)
  {
    ctl.gui()->addPlot("Torso tilt", mc_rtc::gui::plot::X("Time (s)", [this]() { return stateTime_; }),
                        mc_rtc::gui::plot::Y(
                            "Torso Rot X", [this, getRPYDeg]() { return getRPYDeg(torso_)[0]; },
                            Color(0.6, 0, 0, 1)),
                        mc_rtc::gui::plot::Y(
                            "Torso Rot Y", [this, getRPYDeg]() { return getRPYDeg(torso_)[1]; },
                            Color(0, 0.5, 0.2, 1)),
                        mc_rtc::gui::plot::Y(
                            "Model Torso Rot X",
                            [this, getRPYDeg]() { return getRPYDeg(torsoTask_->frame().position())[0]; },
                            Color(0.9, 0.45, 0.3, 1)),
                        mc_rtc::gui::plot::Y(
                            "Model Torso Rot Y",
                            [this, getRPYDeg]() { return getRPYDeg(torsoTask_->frame().position())[1]; },
                            Color(0.4, 0.8, 0.6, 1)));
  }
}

bool RobogamiTorsoTiltPBVS::run(mc_control::fsm::Controller & ctl)
{
  // Bail out to StretchOut if a Vicon connection is lost
  auto now = std::chrono::steady_clock::now();
  double torsoAge = std::chrono::duration<double>(now - lastTorsoMsgTime_.load()).count();
  double eeAge = std::chrono::duration<double>(now - lastEEMsgTime_.load()).count();
  bool torsoStale = gotTorsoUpdate_ && torsoAge > viconTimeout_;
  bool eeStale = gotEEUpdate_ && eeAge > viconTimeout_;
  if(torsoStale || eeStale)
  {
    mc_rtc::log::warning(
        "[{}] Vicon connection lost (torso last update {:.2f}s ago, ee {:.2f}s ago, timeout {:.2f}s) -- falling back to "
        "StretchOut",
        name(), torsoAge, eeAge, viconTimeout_);
    output("ViconTimeout");
    return true;
  }

  // Update torso pose from new Vicon data
  if(gotTorsoUpdate_)
  {
    sva::PTransformd currentTarget = torsoTask_->target();
    torsoTask_->target(sva::PTransformd(torso_.rotation(), currentTarget.translation()));
  }

  // Update end-efector task error from new Vicon data
  if(gotEEUpdate_) { eeTask_->error(ee_); }

  stateTime_ += ctl.solver().dt();

  return false;
}

void RobogamiTorsoTiltPBVS::teardown(mc_control::fsm::Controller & ctl)
{
  spinning_ = false;
  if(rosThread_.joinable()) { rosThread_.join(); }

  ctl.solver().removeTask(eeTask_);

  ctl.gui()->removeCategory({name()});
  if(plotEE_) { ctl.gui()->removePlot("EE tilt"); }
  if(plotTorso_) { ctl.gui()->removePlot("Torso tilt"); }

  ctl.logger().removeLogEntry(name() + "_torso_filt_rpy");
  ctl.logger().removeLogEntry(name() + "_torso_raw_rpy");
  ctl.logger().removeLogEntry(name() + "_ee_filt_rpy");
  ctl.logger().removeLogEntry(name() + "_ee_raw_rpy");

  mc_rtc::log::info("[{}] teardown done", name());
}

void RobogamiTorsoTiltPBVS::monitorROS()
{
  auto subTorso = node_->create_subscription<geometry_msgs::msg::PoseStamped>(
      rosTopicTorso_, 10, std::bind(&RobogamiTorsoTiltPBVS::updateTorso, this, std::placeholders::_1));
  auto subEE = node_->create_subscription<geometry_msgs::msg::PoseStamped>(
      rosTopicEE_, 10, std::bind(&RobogamiTorsoTiltPBVS::updateEE, this, std::placeholders::_1));

  rclcpp::Rate rate(rosRate_);
  spinning_ = true;
  while(spinning_ && rclcpp::ok())
  {
    rclcpp::spin_some(node_);
    rate.sleep();
  }

  mc_rtc::log::info("[{}] ROS thread terminated", name());
}

void RobogamiTorsoTiltPBVS::updateTorso(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
{
  torsoRaw_ = sva::PTransformd(
      Eigen::Quaterniond(msg->pose.orientation.w, msg->pose.orientation.x, msg->pose.orientation.y,
                         msg->pose.orientation.z)
          .inverse(),
      Eigen::Vector3d(msg->pose.position.x, msg->pose.position.y, msg->pose.position.z));
  filterTorso_.addSample(torsoRaw_);
  torso_ = filterTorso_.getMedian();
  gotTorsoUpdate_ = true;
  lastTorsoMsgTime_ = std::chrono::steady_clock::now();
}

void RobogamiTorsoTiltPBVS::updateEE(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
{
  eeRaw_ = sva::PTransformd(
      Eigen::Quaterniond(msg->pose.orientation.w, msg->pose.orientation.x, msg->pose.orientation.y,
                         msg->pose.orientation.z)
          .inverse(),
      Eigen::Vector3d(msg->pose.position.x, msg->pose.position.y, msg->pose.position.z));
  filterEE_.addSample(eeRaw_);
  ee_ = filterEE_.getMedian();
  gotEEUpdate_ = true;
  lastEEMsgTime_ = std::chrono::steady_clock::now();
}

EXPORT_SINGLE_STATE("RobogamiTorsoTiltPBVS", RobogamiTorsoTiltPBVS)
