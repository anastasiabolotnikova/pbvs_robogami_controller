#!/usr/bin/env bash
# Record an unattended PBVSRobogamiController run for estimate_payload.py: runs mc_rtc_ticker headless
# with the ROS plugin and logging on, alongside simulate_vicon_publisher.py (scripted torso sway).
# Your mc_rtc configs are untouched: a temporary global config plus a controller config overlay
# (FSM transitions set to Auto) are written to the output directory.
#
# Usage: record_pbvs_run.sh [output_dir] [duration_s] [extra robot module path, e.g. mc_robogami/build/src]
# Then:  python3 estimate_payload.py <output_dir>/logs/pbvs-PBVSRobogamiController-latest.bin
set -euo pipefail

OUT=$(realpath -m "${1:-./pbvs_run}")
DURATION=${2:-60}
ROBOT_PATH=${3:-}
SCRIPTS=$(dirname "$(realpath "$0")")
TORSO=$(ros2 pkg prefix person_description)/share/person_description

mkdir -p "$OUT/ctrl/etc" "$OUT/logs"
cat > "$OUT/mc_rtc.yaml" <<EOF
MainRobot:
  module: [object, "$TORSO", male_torso]
Enabled: [PBVSRobogamiController]
Timestep: 0.005
Log: true
LogPolicy: threaded
LogDirectory: $OUT/logs
LogTemplate: pbvs
Plugins: [ROS]
ControllerModulePaths: [$OUT/ctrl]
LoadUserConfiguration: false
EOF
if [ -n "$ROBOT_PATH" ]; then echo "RobotModulePaths: [$(realpath "$ROBOT_PATH")]" >> "$OUT/mc_rtc.yaml"; fi
cat > "$OUT/ctrl/etc/PBVSRobogamiController.yaml" <<EOF
StepByStep: false
transitions:
- [PBVSRobogamiController_Initial, OK, StretchOut, Auto]
- [StretchOut, OK, TorsoTiltPBVS, Auto]
- [TorsoTiltPBVS, ViconTimeout, StretchOut, Auto]
EOF

mc_rtc_ticker -f "$OUT/mc_rtc.yaml" --run-for "$DURATION" > "$OUT/ticker.log" 2>&1 &
TICKER=$!
python3 "$SCRIPTS/simulate_vicon_publisher.py" > "$OUT/vicon.log" 2>&1 &
VICON=$!
trap 'kill $VICON 2>/dev/null || true' EXIT
wait $TICKER
echo "Log: $OUT/logs/pbvs-PBVSRobogamiController-latest.bin"
grep "Starting state" "$OUT/ticker.log" || true
