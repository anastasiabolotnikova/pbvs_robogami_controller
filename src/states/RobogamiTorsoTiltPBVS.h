#pragma once

#include <mc_control/fsm/Controller.h>
#include <mc_control/fsm/State.h>
#include <mc_rbdyn/rpy_utils.h>
#include <mc_rtc_ros/ros.h>
#include <mc_tasks/PositionBasedVisServoTask.h>
#include <mc_tasks/TransformTask.h>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rclcpp/rclcpp.hpp>

#include <atomic>
#include <chrono>
#include <mutex>
#include <thread>

#include "MedianFilter.h"

/** Median-filters a stream of poses. Window size defaults to 1 sample (no filtering);
 * call resize() with the desired window before feeding it samples. */
struct PTFilter
{
public:
  Eigen::Vector3d rpy_f_;

  void resize(int windowSize)
  {
    filter_X_rot_.resize(windowSize);
    filter_Y_rot_.resize(windowSize);
    filter_Z_rot_.resize(windowSize);
    filter_X_.resize(windowSize);
    filter_Y_.resize(windowSize);
    filter_Z_.resize(windowSize);
  }

  void addSample(sva::PTransformd s)
  {
    filter_X_.addSample(s.translation()[0]);
    filter_Y_.addSample(s.translation()[1]);
    filter_Z_.addSample(s.translation()[2]);

    auto rpy = mc_rbdyn::rpyFromMat(s.rotation());
    filter_X_rot_.addSample(rpy[0]);
    filter_Y_rot_.addSample(rpy[1]);
    filter_Z_rot_.addSample(rpy[2]);

    rpy_f_ = Eigen::Vector3d(filter_X_rot_.getMedian(), filter_Y_rot_.getMedian(), filter_Z_rot_.getMedian());
    m_med_ = sva::PTransformd(mc_rbdyn::rpyToMat(rpy_f_),
                              Eigen::Vector3d(filter_X_.getMedian(), filter_Y_.getMedian(), filter_Z_.getMedian()));
  }

  sva::PTransformd getMedian() { return m_med_; }

private:
  MedianFilter<double> filter_X_rot_;
  MedianFilter<double> filter_Y_rot_;
  MedianFilter<double> filter_Z_rot_;

  MedianFilter<double> filter_X_;
  MedianFilter<double> filter_Y_;
  MedianFilter<double> filter_Z_;

  sva::PTransformd m_med_;
};

struct RobogamiTorsoTiltPBVS : mc_control::fsm::State
{
  void configure(const mc_rtc::Configuration & config) override;

  void start(mc_control::fsm::Controller & ctl) override;

  bool run(mc_control::fsm::Controller & ctl) override;

  void teardown(mc_control::fsm::Controller & ctl) override;

private:
  std::string eeRobot_;
  std::string eeFrame_ = "endEffector";

  std::string rosTopicTorso_;
  std::string rosTopicEE_;
  double rosRate_ = 100.0;

  double eeStiffness_ = 30.0;
  double eeWeight_ = 300.0;

  int torsoFilterSize_ = 3;
  int eeFilterSize_ = 3;

  double viconTimeout_ = 0.5;

  // Reject (and warn about) a new Vicon sample whose orientation jumps more than this
  double viconMaxJumpDeg_ = 30.0;

  // Don't apply a measured tilt correction larger than this many degrees to the QP
  double eeMaxTiltDeg_ = 90.0;
  double torsoMaxTiltDeg_ = 45.0;

  double eeRampDuration_ = 1.0;

  bool plotTorso_ = false;
  bool plotEE_ = true;

  void monitorROS();
  void updateTorso(const geometry_msgs::msg::PoseStamped::SharedPtr msg);
  void updateEE(const geometry_msgs::msg::PoseStamped::SharedPtr msg);

  // Thread-safe reads of torso_/torsoRaw_/ee_/eeRaw_
  sva::PTransformd torso() const;
  sva::PTransformd torsoRaw() const;
  sva::PTransformd ee() const;
  sva::PTransformd eeRaw() const;

  static double angularJumpDeg(const sva::PTransformd & from, const sva::PTransformd & to);
  /** Angle between the z axis of the pose and the z axis of its reference frame (deg); ignores rotation about z. */
  static double tiltDeg(const sva::PTransformd & pose);

  mc_rtc::NodeHandlePtr node_;
  std::thread rosThread_;
  std::atomic<bool> spinning_{false};

  std::shared_ptr<mc_tasks::TransformTask> torsoTask_;
  std::shared_ptr<mc_tasks::PositionBasedVisServoTask> eeTask_;
  const mc_rbdyn::RobotFrame * eeFramePtr_ = nullptr;
  Eigen::Matrix3d torsoMountBaseline_ = Eigen::Matrix3d::Identity();

  PTFilter filterTorso_;
  PTFilter filterEE_;

  mutable std::mutex poseMutex_;
  sva::PTransformd torso_ = sva::PTransformd::Identity();
  sva::PTransformd torsoRaw_ = sva::PTransformd::Identity();
  sva::PTransformd ee_ = sva::PTransformd::Identity();
  sva::PTransformd eeRaw_ = sva::PTransformd::Identity();

  std::atomic<bool> gotTorsoUpdate_{false};
  std::atomic<bool> gotEEUpdate_{false};

  std::atomic<std::chrono::steady_clock::time_point> lastTorsoMsgTime_;
  std::atomic<std::chrono::steady_clock::time_point> lastEEMsgTime_;

  double stateTime_ = 0.0;
};
