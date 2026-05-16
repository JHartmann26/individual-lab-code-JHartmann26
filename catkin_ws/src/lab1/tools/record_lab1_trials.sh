#!/usr/bin/env bash
set -euo pipefail

# Run this after Gazebo and the lab1 node are already running.
# It records the topics required for the Lab 1 plots while sending each motion command.

BAG_DIR="${BAG_DIR:-$(pwd)/deliverables/bags}"
TOPICS="${TOPICS:-/imu /odom /cmd_vel}"
mkdir -p "$BAG_DIR"

record_trial() {
  local name="$1"
  local duration="$2"
  local command="$3"
  local bag="$BAG_DIR/${name}.bag"

  echo "Recording $name for ${duration}s -> $bag"
  rm -f "$bag" "$bag.active"
  rosbag record -O "$bag" $TOPICS &
  local record_pid=$!
  sleep 2
  eval "$command"
  sleep "$duration"
  kill -INT "$record_pid"
  wait "$record_pid" || true
  sleep 1
}

record_trial circle 28 \
  "rostopic pub /lab1/command std_msgs/String \"data: 'circle:0.5'\" -1"

record_trial square 40 \
  "rostopic pub /lab1/command std_msgs/String \"data: 'square:0.5'\" -1"

record_trial nav_goal 25 \
  "rostopic pub /lab1/pose geometry_msgs/Pose \"{position: {x: 1.0, y: 0.5, z: 0.0}, orientation: {x: 0.0, y: 0.0, z: 0.7071, w: 0.7071}}\" -1"

record_trial dance 45 \
  "rostopic pub /lab1/command std_msgs/String \"data: 'dance'\" -1"

printf '\nDone. Bags are in %s\n' "$BAG_DIR"
