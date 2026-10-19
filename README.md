# PBVSRobogamiController 
Robogami torso-tilt compensation
================

![PBVSRobogamiController demo](doc/doc_cntrl.gif)

A limb composed of robogami modules is attached to a human's torso, and its top module holds a cup so that liquid in it does not spill while the person moves their torso. Torso and end-effector poses are measured by a Vicon system and are used as a feedback in mc_rtc controller.

## Requirements

Clone `torso_description` ROS package into `catkin_data_ws/src/mc_rtc_data/` and rebuild ROS workspace

```
git clone https://github.com/anastasiabolotnikova/torso_description.git
```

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
# `ros2 pkg prefix torso_description`, in place of <path>
MainRobot:
  module: [object, "<path>/share/torso_description", torso]
# Enabled controllers
Enabled: [PBVSRobogamiController]
```

The number of Robogami modules chained onto `torso` is controlled by
`etc/PBVSRobogamiController.in.yaml`'s `numModules` entry (default 3): `robogami_1`
(attached to `torso`) through `robogami_<numModules>` (holding the end-effector).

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