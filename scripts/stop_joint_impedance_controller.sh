#!/usr/bin/env bash
set -euo pipefail

CONTROLLER_NAME="${1:-joint_impedance_controller}"

rosservice call /controller_manager/switch_controller \
  "{start_controllers: [], stop_controllers: ['${CONTROLLER_NAME}'], strictness: 2, start_asap: false, timeout: 0.0}"

rosservice call /controller_manager/unload_controller \
  "name: '${CONTROLLER_NAME}'"
