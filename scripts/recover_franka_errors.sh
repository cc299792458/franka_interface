#!/usr/bin/env bash
set -euo pipefail

ACTION_TOPIC="${1:-/franka_control/error_recovery/goal}"

rostopic pub -1 "${ACTION_TOPIC}" franka_msgs/ErrorRecoveryActionGoal "{}"
