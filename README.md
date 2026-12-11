# PBVSRobogamiController 
Robogami torso-tilt compensation
================

![PBVSRobogamiController demo](doc/doc_cntrl.gif)

A limb composed of robogami modules is attached to a human's torso, and its top module holds a cup so that liquid in it does not spill while the person moves their torso. Torso and end-effector poses are measured by a Vicon system and are used as a feedback in mc_rtc controller.

## Requirements

Clone the `person_description` ROS package into `catkin_data_ws/src/` and rebuild the ROS workspace (the robogami
superbuild does this)

```
git clone https://github.com/anastasiabolotnikova/person_description.git
```

The cup held at the end-effector is described in this repository (`description/`: a cylinder, used from the source
tree).

## Clone

```
git clone https://github.com/anastasiabolotnikova/pbvs_robogami_controller.git
```

## Build
```
mkdir -p build
cd build
cmake ../ -DCMAKE_BUILD_TYPE=RelWithDebInfo
make
sudo make install
```

## Configure
Modify the mc_rtc configuration file `$INSTALL_PREFIX/etc/mc_rtc.yaml` (or, if you have one,
`$HOME/.config/mc_rtc/mc_rtc.yaml`, which takes priority) so that it uses the human torso as the
main robot and enables the newly installed PBVSRobogamiController:
```
# What robot is being controlled -- substitute the real resolved path, e.g. via
# `ros2 pkg prefix person_description`, in place of <path>
MainRobot:
  module: [object, "<path>/share/person_description", male_torso]
# Enabled controllers
Enabled: [PBVSRobogamiController]
```

The number of Robogami modules chained onto `torso` is controlled by
`etc/PBVSRobogamiController.in.yaml`'s `numModules` entry (default 3): `robogami_1`
(attached to `torso`) through `robogami_<numModules>` (holding the end-effector).

### Torque limits (simulation only)

> **Needs Tasks with the self-contact fix.** Released Tasks ignores one side of every contact within one robot in the
> dynamics (`src/QPMotionConstr.cpp`), so each module's leg closures act as external supports: the upper modules'
> weight never reaches the lower modules' motors, the logged torques are far too low and the limits are not
> enforced. With the fix (Tasks branch `selfContactForces`), 3 modules at a 50% limit give motor torques in line with
> `scripts/estimate_payload.py` (big `l1` up to about 24% of stall) and a 5% limit makes the QP fail as it should.

`dynamics: {enabled: true}` replaces each module's kinematics constraint by a dynamics constraint that also limits
the motor torques, to `stallTorqueFraction` (default 0.5) of each module's URDF effort, i.e. of the motor stall
torque (big 1.9, medium 1.4, small 0.92 Nm). The passive joints are unactuated (`passiveTorqueLimit`,
default 0 Nm), so the load goes through the closed leg chains. Because the descriptions' contact surfaces are single points that can only push, the
structural surfaces (`rigidSurfaces` of every module, and the torso's `Front`) are replaced at start by surfaces
that transmit a full wrench (three points on a circle of `rigidSurfaceRadius`, 10 mm, each with two opposite friction
cones). The torso stays kinematic. Logged: `torque_<module>_<motor>`, `torqueStallRatio_<module>_<motor>`; GUI:
`Robogami/Torque` shows the largest share of stall.

It is off by default because it is too slow for real time: with 3 modules a control cycle takes about 18 ms instead
of 2.5 ms (5 ms time step), almost all of it in the QP solver, which has many more contact force variables (with
four points per surface it was 32 ms). Use it for offline simulation only. In simulation with the real-time
simulated Vicon, the controller then runs slower than real time, which changes the latency and the apparent sway
speed, so tilt errors are not directly comparable with real-time runs: end-effector tilt 0.9-1.1 deg roll and
0.6 deg pitch (mean) with torque limits, 0.55 / 0.55 deg without (torso sway about 26 deg roll, 13 deg pitch).
The torque split
is not unique (the QP has no torque objective): the constraint guarantees that a split within the limits exists,
and the logged torques are one such split. The cup is not a physical load, so the motors stay below a few percent
of stall.

## Run

Terminal 1
```
ros2 launch mc_rtc_ticker display.launch
```

Terminal 2
```
mc_rtc_ticker
```

### Testing without a real Vicon system

`scripts/simulate_vicon_publisher.py` publishes `geometry_msgs/PoseStamped` on
`/third_arm_1/vicon/base` and `/third_arm_1/vicon/ee`: a sinusoidal torso tilt on `base`, and on
`ee` the mechanism's actual simulated pose (read back live via TF from `control/robogami_3/endEffector`,
published by mc_rtc's ROS plugin -- `--ee-tf-frame` to change), plus marker noise on both. This
requires `mc_rtc_ticker` to already be running so the TF frames exist.

```
python3 scripts/simulate_vicon_publisher.py
```