#!/usr/bin/env bash
set -euo pipefail

ROBOT_IP="${1:-172.16.0.2}"
WAYPOINT_PLAYER_ENABLED="${WAYPOINT_PLAYER_ENABLED:-true}"
WAYPOINT_SOURCE_RATE="${WAYPOINT_SOURCE_RATE:-40.0}"
WAYPOINT_RATE="${WAYPOINT_RATE:-200.0}"

exec roslaunch franka_interface full_system_relaxed.launch \
  robot_ip:="${ROBOT_IP}" \
  enable_waypoint_player:="${WAYPOINT_PLAYER_ENABLED}" \
  waypoint_source_rate:="${WAYPOINT_SOURCE_RATE}" \
  waypoint_rate:="${WAYPOINT_RATE}"
