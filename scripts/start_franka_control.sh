#!/usr/bin/env bash
set -euo pipefail

ROBOT_IP="${1:-172.16.0.2}"
LOAD_GRIPPER="${2:-false}"

roslaunch franka_control franka_control.launch \
  robot_ip:="${ROBOT_IP}" \
  load_gripper:="${LOAD_GRIPPER}"
