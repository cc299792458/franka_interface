# Franka Interface Command Guide

This document is shown by the host command `my_command`.

## Safety rules

- Keep the robot stationary and keep the user stop available.
- Enable FCI in Desk before starting the ROS stack.
- Joint positions and joint targets use radians unless a command says `deg`.
- Send only one arm motion command source at a time.
- Do not publish raw torque commands during normal operation.
- Test small motions first and verify the state after every motion.

## 1. Start the full system

Run this on the NUC host, not inside the container:

```bash
start-franka
```

This command:

1. Starts `franka_fci_dev` if the container is stopped.
2. Sources `/opt/ros/noetic/setup.bash`.
3. Sources `/root/catkin_ws/devel/setup.bash`.
4. Executes `start_full_system.sh` with robot IP `172.16.0.2`.
5. Attaches the terminal to the ROS launch process.

Press `Ctrl+C` in this terminal to stop the complete ROS stack. After it
stops, run `start-franka` again for a fresh launch.

The command is intentionally attached to the terminal. If the SSH session
closes, the ROS stack may also terminate. Use `tmux` or `screen` only when the
stack must survive an SSH disconnect.

## 2. Open a ROS shell

Use a second NUC terminal while `start-franka` is running:

```bash
sudo docker exec -it franka_fci_dev bash
source /opt/ros/noetic/setup.bash
source /root/catkin_ws/devel/setup.bash
```

All commands in the remaining sections run in this container shell unless
stated otherwise.

## 3. Read robot state

Read one complete Franka state message:

```bash
rostopic echo -n 1 /franka_state_controller/franka_states
```

Useful fields include `q`, `q_d`, `dq`, `tau_J`, `tau_J_d`, `tau_ext_hat_filtered`,
`O_T_EE`, `robot_mode`, `current_errors`, and `last_motion_errors`.

Read the gripper joint state:

```bash
rostopic echo -n 1 /franka_gripper/joint_states
```

Check active controllers:

```bash
rosservice call /controller_manager/list_controllers
```

Check the main ROS nodes:

```bash
rosnode list | grep -E 'franka|gripper|joint|robot_state'
```

Read controller debug data. The message layout is:

```text
[0:7]   tau_commanded
[7:14]  tau_measured
[14:21] tau_J_d
[21:28] coriolis
[28:35] q_actual
[35:42] q_controller_target
[42:49] dq_filtered
```

```bash
rostopic echo -n 1 /joint_impedance_controller/debug_tau
```

Print actual `q`, controller target, and their difference:

```bash
rosrun franka_interface read_joint_target_once.py
```

## 4. Small joint motion tests

The recommended relative step command uses the linear interpolator's current
commanded target as its starting point:

```bash
rosrun franka_interface send_joint_step.py \
  _joint_index:=1 _step_deg:=5.0
```

`_joint_index` is from 1 to 7. A negative value moves in the opposite
direction. The default interpolation duration is configured in
`config/joint_linear_interpolator.yaml`.

Send an absolute seven-joint target with the default duration:

```bash
rostopic pub -1 /joint_linear_interpolator/target \
  std_msgs/Float64MultiArray \
  "data: [0.0, -0.785398, 0.0, -2.35619, 0.0, 1.5708, 0.785398]"
```

Send an absolute target with duration in seconds as the eighth value:

```bash
rostopic pub -1 /joint_linear_interpolator/target \
  std_msgs/Float64MultiArray \
  "data: [0.0, -0.785398, 0.0, -2.35619, 0.0, 1.5708, 0.785398, 3.0]"
```

Send a relative seven-joint delta. The interpolator adds this delta to its
current commanded target, not directly to the measured position:

```bash
rostopic pub -1 /joint_linear_interpolator/delta \
  std_msgs/Float64MultiArray \
  "data: [0.087266, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]"
```

## 5. Waypoint trajectory

The full launch starts the waypoint player with a default 40 Hz source rate
and 200 Hz output rate. For the standard one-joint test:

```bash
rosrun franka_interface send_joint_step_trajectory.py \
  _joint_index:=1 _step_deg:=5.0 \
  _duration:=2.0 _source_rate:=40.0
```

This reads the current controller target and publishes a complete trajectory
to `/joint_waypoint_player/trajectory`. Use the waypoint player for planned
trajectories; do not run it at the same time as a competing target or delta
command.

## 6. Gripper commands

Open the gripper:

```bash
rostopic pub -1 /gripper_interface/open std_msgs/Empty "{}"
```

Close with the configured default force, currently 30 N:

```bash
rostopic pub -1 /gripper_interface/close std_msgs/Empty "{}"
```

Close with an explicit force, in newtons:

```bash
rostopic pub -1 /gripper_interface/close_force std_msgs/Float64 \
  "data: 10.0"
```

Move to an absolute opening width, in meters:

```bash
rostopic pub -1 /gripper_interface/move std_msgs/Float64 \
  "data: 0.04"
```

## 7. MCP tools from MIX

The host MCP server stays online even when the ROS stack is stopped. The
available tools are:

```text
get_status
get_robot_state
get_full_robot_state
move_to_joint_target
track_joint_trajectory
open_gripper
close_gripper
```

`move_gripper` is disabled in the MCP server by default. MCP motion tools
reject commands while the ROS gateway, FCI, or robot is not ready. They do not
queue commands for later execution.

Typical read-only requests from MIX:

```text
franka_robot.get_status()
franka_robot.get_robot_state()
franka_robot.get_full_robot_state()
```

## 8. Restart cycle

Stop the current stack in the terminal running `start-franka`:

```text
Ctrl+C
```

Then start a clean stack again:

```bash
start-franka
```

No `catkin_make` is required for this start/stop cycle.
