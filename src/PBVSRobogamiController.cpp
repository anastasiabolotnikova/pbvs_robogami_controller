#include "PBVSRobogamiController.h"

#include <mc_control/Contact.h>
#include <mc_rbdyn/GripperSurface.h>
#include <mc_rbdyn/RobotLoader.h>
#include <mc_rbdyn/rpy_utils.h>
#include <mc_rtc/constants.h>
#include <mc_solver/ContactConstraint.h>
#include <mc_solver/KinematicsConstraint.h>
#include <mc_tasks/PostureTask.h>

PBVSRobogamiController::PBVSRobogamiController(mc_rbdyn::RobotModulePtr rm,
                                               double dt,
                                               const mc_rtc::Configuration & config)
: mc_control::fsm::Controller(rm, dt, config)
{
  int numModules = config("numModules", 3);
  if(numModules < 1)
  {
    mc_rtc::log::error_and_throw("PBVSRobogamiController: numModules must be >= 1, got {}", numModules);
  }

  // Loading requested number of robogami modules
  auto moduleVariant = [numModules](int i) -> std::string
  {
    if(numModules == 1 || i == 1) { return "robogami_big"; }
    if(i == numModules) { return "robogami_small"; }
    return "robogami_medium";
  };
  std::map<std::string, mc_rbdyn::RobotModulePtr> robogamiModules;
  auto moduleKinematicsDamper = config("moduleKinematicsDamper", std::array<double, 3>{0.1, 0.01, 0.5});
  double modulePostureStiffness = config("modulePostureStiffness", 1.0);
  double modulePostureWeight = config("modulePostureWeight", 10.0);
  // Torque limits (see etc/PBVSRobogamiController.in.yaml, "dynamics")
  mc_rtc::Configuration dynamicsConfig = config("dynamics", mc_rtc::Configuration{});
  bool torqueLimits = dynamicsConfig("enabled", false);
  double rigidRadius = dynamicsConfig("rigidSurfaceRadius", 0.01);
  if(torqueLimits)
  {
    // The torso to first module contact takes its force model from the torso's surface
    makeSurfaceRigid(robots().robot("torso"), "Front", rigidRadius);
  }
  for(int i = 1; i <= numModules; ++i)
  {
    // Load robot module and setup its name
    std::string name = "robogami_" + std::to_string(i);
    moduleNames_.push_back(name);
    std::string variant = moduleVariant(i);
    auto & robogamiModule = robogamiModules[variant];
    if(!robogamiModule) { robogamiModule = mc_rbdyn::RobotLoader::get_robot_module(variant); }
    loadRobot(robogamiModule, name);

    // Robogami joint limits, and with torque limits also motor torque limits
    if(torqueLimits)
    {
      for(const auto & surface : dynamicsConfig("rigidSurfaces", std::vector<std::string>{"Base", "Top", "Leg2", "Leg3",
                                                                                           "TopLeg2", "TopLeg3"}))
      {
        makeSurfaceRigid(robots().robot(name), surface, rigidRadius);
      }
      constraints_.push_back(moduleDynamics(name, dynamicsConfig));
    }
    else
    {
      constraints_.push_back(std::make_shared<mc_solver::KinematicsConstraint>(
          robots(), robots().robotIndex(name), dt, moduleKinematicsDamper));
    }
    solver().addConstraintSet(*constraints_.back());

    // Min and max distance constraints
    addDistanceLimits(name, name, robots().robotModule(robots().robotIndex(name)).essentialDistanceLimits());

    // Intra-module contact constraints for closed-chains
    addContact(mc_control::Contact(name, name, "Leg2", "TopLeg2"));
    addContact(mc_control::Contact(name, name, "Leg3", "TopLeg3"));

    // Default posture task
    auto postureTask =
        std::make_shared<mc_tasks::PostureTask>(solver(), robots().robotIndex(name), modulePostureStiffness,
                                                modulePostureWeight);
    postureTask->name("FSM_" + postureTask->name());
    posture_tasks_[name] = postureTask;
    solver().addTask(postureTask);
  }

  // Attach the modules together: torso -> robogami_1 -> ... -> robogami_<numModules>
  mc_control::Contact torsoToFirstModule("torso", moduleNames_.front(), "Front", "Base");
  std::vector<mc_control::Contact> moduleChainContacts;
  for(size_t i = 0; i + 1 < moduleNames_.size(); ++i)
  {
    moduleChainContacts.emplace_back(moduleNames_[i], moduleNames_[i + 1], "Top", "Base");
  }
  // Torso to base module contact
  addContact(torsoToFirstModule);
  for(const auto & c : moduleChainContacts) { addContact(c); }

  // Get contact ID
  auto contactId = [this](const mc_control::Contact & c)
  {
    mc_rbdyn::Contact rc(robots(), robots().robotIndex(*c.r1), robots().robotIndex(*c.r2), c.r1Surface, c.r2Surface,
                         c.friction);
    return rc.contactId(robots());
  };

  // Create contact constraint of type position
  auto positionContactConstraint =
      std::make_shared<mc_solver::ContactConstraint>(dt, mc_solver::ContactConstraint::ContactType::Position);
  solver().addConstraintSet(*positionContactConstraint);
  constraints_.push_back(positionContactConstraint);

  // Exclude intra-module (leg self-contact) contacts from the list of velocity-type contact constraints
  for(const auto & name : moduleNames_)
  {
    contact_constraint_->contactConstr()->addVirtualContact(contactId({name, name, "Leg2", "TopLeg2"}));
    contact_constraint_->contactConstr()->addVirtualContact(contactId({name, name, "Leg3", "TopLeg3"}));
  }
  // Exclude inter-module (chain) contacts from the list of velocity-type contact constraints
  for(const auto & c : moduleChainContacts) { contact_constraint_->contactConstr()->addVirtualContact(contactId(c)); }
  
  // Exclude torso to base robogami contact from the list of position-type contact constaints
  positionContactConstraint->contactConstr()->addVirtualContact(contactId(torsoToFirstModule));

  if(torqueLimits)
  {
    for(const auto & m : motorTorques_)
    {
      logger().addLogEntry("torque_" + m.module + "_" + m.joint,
                           [this, &m]() { return robots().robot(m.module).mbc().jointTorque[m.jointIndex][0]; });
      logger().addLogEntry("torqueStallRatio_" + m.module + "_" + m.joint,
                           [this, &m]()
                           { return std::abs(robots().robot(m.module).mbc().jointTorque[m.jointIndex][0]) / m.stall; });
    }
    gui()->addElement({"Robogami", "Torque"},
                      mc_rtc::gui::Label("Largest motor torque [% of stall]",
                                         [this]()
                                         {
                                           double r = 0.0;
                                           std::string which;
                                           for(const auto & m : motorTorques_)
                                           {
                                             double ri = std::abs(robots().robot(m.module).mbc().jointTorque[m.jointIndex][0])
                                                         / m.stall;
                                             if(ri > r)
                                             {
                                               r = ri;
                                               which = m.module + "/" + m.joint;
                                             }
                                           }
                                           return fmt::format("{:.1f} ({})", 100.0 * r, which);
                                         }));
  }
  else
  {
    mc_rtc::log::info("PBVSRobogamiController: torque limits disabled (dynamics/enabled is false)");
  }

  mc_rtc::log::success("PBVSRobogamiController init done ({} module(s))", numModules);
}

void PBVSRobogamiController::makeSurfaceRigid(mc_rbdyn::Robot & robot, const std::string & surface, double radius)
{
  // The descriptions' single-point planar surfaces can only push. A gripper surface (bilateral contact) with three
  // points around the origin, each with two opposite friction cones, transmits a full wrench, as needed for the
  // connections that are rigid in the model (closed leg chains, torso mounting, module stacking).
  if(!robot.hasSurface(surface))
  {
    mc_rtc::log::warning("PBVSRobogamiController: no surface {} on {} to make rigid", surface, robot.name());
    return;
  }
  const auto & old = robot.surface(surface);
  std::vector<sva::PTransformd> points;
  // Equilateral triangle on a circle of the given radius: the shortest lever arm is radius / 2
  for(double a : {mc_rtc::constants::PI / 2.0, mc_rtc::constants::PI * 7.0 / 6.0, mc_rtc::constants::PI * 11.0 / 6.0})
  {
    Eigen::Vector3d p(radius * std::cos(a), radius * std::sin(a), 0.0);
    points.emplace_back(Eigen::Matrix3d::Identity(), p);
    points.emplace_back(sva::RotX(mc_rtc::constants::PI), p);
  }
  robot.addSurface(std::make_shared<mc_rbdyn::GripperSurface>(surface, old.bodyName(), old.X_b_s(), old.materialName(),
                                                              points, sva::PTransformd::Identity(), 0.0),
                   false);
}

std::shared_ptr<mc_solver::DynamicsConstraint> PBVSRobogamiController::moduleDynamics(
    const std::string & module,
    const mc_rtc::Configuration & config)
{
  auto & robot = robots().robot(module);
  auto motors = config("motors", std::vector<std::string>{"l1", "l2", "l3"});
  double fraction = config("stallTorqueFraction", 0.5);
  double passiveTorque = config("passiveTorqueLimit", 0.0);
  if(fraction <= 0.0 || fraction > 1.0)
  {
    mc_rtc::log::error_and_throw("PBVSRobogamiController: dynamics/stallTorqueFraction must be in (0, 1], got {}",
                                 fraction);
  }
  // Torque bounds as read from the URDF (motor effort = stall torque); the floating base keeps its zero bounds
  auto & tl = robot.tl();
  auto & tu = robot.tu();
  std::vector<bool> isMotor(robot.mb().nrJoints(), false);
  for(const auto & j : motors)
  {
    auto i = robot.jointIndexByName(j);
    isMotor[i] = true;
    double stall = tu[i][0];
    motorTorques_.push_back({module, j, i, stall});
    tl[i][0] = -fraction * stall;
    tu[i][0] = fraction * stall;
    mc_rtc::log::info("PBVSRobogamiController: {} {} torque limited to {:.3f} Nm ({:.0f}% of {:.2f} Nm stall)", module, j,
                      tu[i][0], fraction * 100.0, stall);
  }
  // Passive joints are not actuated (passiveTorqueLimit, default 0)
  for(int i = 1; i < robot.mb().nrJoints(); ++i)
  {
    if(isMotor[i] || robot.mb().joint(i).dof() == 0) { continue; }
    for(size_t k = 0; k < tl[i].size(); ++k)
    {
      tl[i][k] = -passiveTorque;
      tu[i][k] = passiveTorque;
    }
  }
  auto damper = config("damper", std::array<double, 3>{0.1, 0.01, 0.5});
  double velocityPercent = config("velocityPercent", 0.5);
  return std::make_shared<mc_solver::DynamicsConstraint>(robots(), robot.robotIndex(), solver().dt(), damper,
                                                         velocityPercent);
}

bool PBVSRobogamiController::run()
{
  // Attach the cup to the last robogami module's endEffector
  if(hasRobot("cup") && !moduleNames_.empty())
  {
    robots().robot("cup").posW(robots().robot(moduleNames_.back()).frame("endEffector").position());
  }
  return mc_control::fsm::Controller::run();
}

void PBVSRobogamiController::reset(const mc_control::ControllerResetData & reset_data)
{
  // Initial position of the torso
  Eigen::Vector3d torsoInitialRPY = config()("torsoInitialRPY", Eigen::Vector3d(0., mc_rtc::constants::PI / 2., 0.));
  Eigen::Vector3d torsoInitialPosition = config()("torsoInitialPosition", Eigen::Vector3d(0., 0., 1.0));
  robots().robot("torso").posW(sva::PTransformd(mc_rbdyn::rpyToMat(torsoInitialRPY), torsoInitialPosition));

  // Controller-wide torso pose task
  if(!torsoTask_)
  {
    double torsoStiffness = config()("torsoStiffness", 1000.0);
    double torsoWeight = config()("torsoWeight", 10000.0);
    torsoTask_ = std::make_shared<mc_tasks::TransformTask>(robots().robot("torso").frame("torso"), torsoStiffness,
                                                            torsoWeight);
    double torsoPositionWeight = config()("torsoPositionWeight", 0.1);
    torsoTask_->dimWeight((Eigen::Vector6d() << 1, 1, 1, torsoPositionWeight, torsoPositionWeight, torsoPositionWeight)
                              .finished());
    solver().addTask(torsoTask_);
  }
  torsoTask_->target(robots().robot("torso").posW());

  // GUI button for safety freeze feature
  gui()->addElement(
      {"Safety"},
      mc_rtc::gui::Checkbox(
          "FREEZE (hold current position)", [this]() { return frozen_.load(); },
          [this]()
          {
            frozen_ = !frozen_;
            mc_rtc::log::warning("[PBVSRobogamiController] {}", frozen_.load()
                                                                     ? "FROZEN -- holding current position"
                                                                     : "Unfrozen -- resuming normal operation");
          }));

  auto placeOnTop = [this](const std::string & bottom, const std::string & bottomSurface, const std::string & top,
                           const std::string & topSurface)
  {
    auto & bottomRobot = robots().robot(bottom);
    auto & topRobot = robots().robot(top);
    sva::PTransformd X_0_s1 = bottomRobot.surface(bottomSurface).X_0_s(bottomRobot);
    sva::PTransformd X_s2_b = topRobot.surface(topSurface).X_b_s().inv();
    sva::PTransformd X_b_r2 = topRobot.X_b1_b2(topRobot.surface(topSurface).bodyName(), "base");
    topRobot.posW(X_b_r2 * X_s2_b * X_0_s1);
  };
  // Position first module on the torso's Front surface
  placeOnTop("torso", "Front", moduleNames_.front(), "Base");
  // Position each robogami Base surface on the previous one's Top surface
  for(size_t i = 0; i + 1 < moduleNames_.size(); ++i) { placeOnTop(moduleNames_[i], "Top", moduleNames_[i + 1], "Base"); }

  // Base reset after placement: the contacts take the modules' relative poses from here. It resets the
  // main robot (torso) to the given configuration, so pass the one placed above.
  mc_control::fsm::Controller::reset({robot().mbc().q});


  // Set low posture task weights for every robogami's passive DoFs
  std::map<std::string, double> jointWeights = config()("moduleJointWeights", std::map<std::string, double>{});
  for(const auto & name : moduleNames_)
  {
    auto postureTask = getPostureTask(name);
    postureTask->jointWeights(jointWeights);
    // Hide passive joint posture task target sliders from the GUI
    for(const auto & jw : jointWeights) { gui()->removeElement({"Tasks", postureTask->name(), "Target"}, jw.first); }
  }
}
