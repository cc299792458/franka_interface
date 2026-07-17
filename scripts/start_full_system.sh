#!/usr/bin/env bash
set -euo pipefail

ROBOT_IP="${1:-172.16.0.2}"

roslaunch franka_interface full_system_relaxed.launch robot_ip:="${ROBOT_IP}"
