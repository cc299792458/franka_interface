# franka_interface

A lightweight interface for Franka robots built on top of libfranka and ros.

Features:

- Joint impedance control
- Real-time state access
  - joint position
  - joint velocity
  - joint torque
  - TCP pose
  - TCP velocity
- Simple Python APIs
- C++ backend with pybind11 bindings
- Low latency and minimal dependencies

## Current package

This repository currently provides a ROS 1 `ros_control` controller package:

- package: `franka_interface`
- controller plugin: `franka_interface/JointImpedanceController`
- official-hold config: `config/joint_impedance_official_hold.yaml`
- compliant-hold config: `config/joint_impedance_compliant_hold.yaml`
- very-soft hold config: `config/joint_impedance_very_soft_hold.yaml`
- damping-mode config: `config/joint_impedance_damping_mode.yaml`
- high-damping-mode config: `config/joint_impedance_high_damping_mode.yaml`
- full launch file: `launch/joint_impedance_controller.launch`
- full relaxed arm + gripper launch file: `launch/full_system_relaxed.launch`
- load-only launch file: `launch/load_joint_impedance_controller.launch`
- follow launch file: `launch/joint_impedance_follow.launch`
- relaxed collision launch file: `launch/franka_control_relaxed_collision.launch`
- official-style launch file: `launch/joint_impedance_controller_official_style.launch`
- upstream reference files: `reference/franka_example_controllers/`

The controller implements joint-level impedance:

```text
tau_cmd =
  K * (q_d - q)
  + D * (dq_d - dq_filtered)
  + coriolis_factor * coriolis
```

For `libfranka`/`franka_ros`, joint torque commands are specified without
gravity and friction. This controller follows the official Franka joint
impedance example and does not explicitly add gravity or friction terms to the
commanded torque. Coriolis compensation is enabled by default.

## Build inside the Ubuntu 20.04 Docker/franka_ros environment

The recommended layout is to place this repository inside the container's
catkin workspace `src` directory:

```bash
cd ~/catkin_ws/src
ln -s /path/in/container/franka_interface franka_interface
cd ~/catkin_ws
catkin_make
source devel/setup.bash
```

If the repository is mounted from the Ubuntu 22.04 host, start the container
with the repository bind-mounted, then build inside Ubuntu 20.04:

```bash
docker run --rm -it --net=host --privileged \
  -v /home/sqz/projects/franka_interface:/root/catkin_ws/src/franka_interface \
  <your-franka-ros-image> bash
```

Inside the container:

```bash
source /opt/ros/noetic/setup.bash
cd /root/catkin_ws
catkin_make
source devel/setup.bash
```

## Run

Start with `config/joint_impedance_official_hold.yaml`, which uses the same
joint gains as the official Franka joint impedance example but holds the
current joint pose instead of generating the Cartesian circular trajectory.
After that is stable, switch to `config/joint_impedance_compliant_hold.yaml`
for hand-guided compliance tests.

- `arm_id`: usually `panda`
- `joint_names`: must match the robot namespace
- `k_gains`, `d_gains`: use the official-hold profile first, then tune the compliant profile slowly

Launch:

```bash
roslaunch franka_interface joint_impedance_controller.launch robot_ip:=<robot-ip>
```

Command a 7-DoF joint target:

```bash
rostopic pub -1 /joint_impedance_controller/command std_msgs/Float64MultiArray \
  "data: [0.0, -0.785398, 0.0, -2.35619, 0.0, 1.5708, 0.785398]"
```

You can also send 14 values: first 7 are `q_d`, last 7 are `dq_d`.

Send a small relative joint step:

```bash
rosrun franka_interface send_joint_step.py _joint_index:=1 _step_deg:=-5.0
```

Run the joint-space linear interpolator separately:

```bash
roslaunch franka_interface joint_linear_interpolator.launch
```

Send a target with default duration:

```bash
rostopic pub -1 /joint_linear_interpolator/target std_msgs/Float64MultiArray \
  "data: [0.0, -0.785398, 0.0, -2.35619, 0.0, 1.5708, 0.785398]"
```

The full relaxed launch also starts this interpolator by default. Override its
publish rate with:

```bash
roslaunch franka_interface full_system_relaxed.launch \
  robot_ip:=172.16.0.2 interpolator_rate:=500.0
```

Send a target with explicit duration as the 8th value. Duration is clamped to
`[1.0, 30.0]` seconds by default:

```bash
rostopic pub -1 /joint_linear_interpolator/target std_msgs/Float64MultiArray \
  "data: [0.0, -0.785398, 0.0, -2.35619, 0.0, 1.5708, 0.785398, 3.0]"
```

Debug data is published at `publish_rate` on:

```text
/joint_impedance_controller/debug_tau
```

The message type is `std_msgs/Float64MultiArray` with this layout:

```text
[0:7]   tau_commanded
[7:14]  tau_measured
[14:21] tau_J_d
[21:28] coriolis
[28:35] q
[35:42] q_d
[42:49] dq_filtered
```

Stop and unload the controller cleanly:

```bash
rosrun franka_interface stop_joint_impedance_controller.sh
```

Run the external follow target node after `franka_control` is running:

```bash
roslaunch franka_interface joint_impedance_follow.launch arm_id:=panda
```

Start Franka control with the default robot IP:

```bash
rosrun franka_interface start_franka_control.sh
```

Start Franka control with relaxed collision thresholds:

```bash
roslaunch franka_interface franka_control_relaxed_collision.launch \
  robot_ip:=172.16.0.2 load_gripper:=false
```

Or start Franka control and the compliant joint impedance controller together:

```bash
roslaunch franka_interface joint_impedance_controller_relaxed_collision.launch \
  robot_ip:=172.16.0.2 load_gripper:=false
```

The relaxed thresholds live in
`config/franka_control_relaxed_collision.yaml`. They reduce reflex sensitivity
for compliance/hand-guiding tests; they do not change libfranka hard torque,
velocity, or acceleration limits.

Start the full relaxed arm + Franka Hand stack:

```bash
roslaunch franka_interface full_system_relaxed.launch robot_ip:=172.16.0.2
```

This launch starts relaxed `franka_control`, the compliant joint impedance
controller, official `franka_gripper`, and the `gripper_interface` wrapper. Do
not also start `franka_gripper.launch` separately when using it.

Convenience script:

```bash
rosrun franka_interface start_full_system.sh
```

Recover Franka reflex/error state:

```bash
rosrun franka_interface recover_franka_errors.sh
```

## Safety notes

- Test with low stiffness first.
- Keep the user stop available.
- Keep the first controller version aligned with the official `PD + coriolis`
  torque command before adding experimental feedforward terms.

## FCI lifecycle supervisor

The repository also contains a host-side supervisor for the existing
`franka_fci_dev` Docker container:

- `host/fci_ros_supervisor.py` manages the container and the full ROS launch
  process group.
- `scripts/fci_state_watch.py` reads the existing
  `/franka_state_controller/franka_states` stream inside the container. It is
  the FCI health signal; the supervisor does not open a second libfranka
  connection.
- `host/fci_supervisorctl.py` reads the machine-readable status file.
- `systemd/fci-ros-supervisor.service` is an installation template for the
  Ubuntu host.

The supervisor uses the already-created container and never runs `docker run`
or replaces it. Install it on the host after checking the paths in the example
environment file:

```bash
sudo install -D -m 0644 systemd/fci-ros-supervisor.env.example \
  /etc/default/fci-ros-supervisor
sudo install -D -m 0644 systemd/fci-ros-supervisor.service \
  /etc/systemd/system/fci-ros-supervisor.service
sudo systemctl daemon-reload
sudo systemctl enable --now fci-ros-supervisor.service
```

Inspect the local machine-readable status and service log with:

```bash
python3 host/fci_supervisorctl.py status
sudo journalctl -u fci-ros-supervisor.service -f
```

The supervisor uses only the state watcher heartbeat for lifecycle decisions:

- `STARTING` / `RUNNING`: the managed stack is running and FCI state messages
  are arriving. `RUNNING` means the heartbeat has been stable, regardless of
  robot mode or error fields.
- `FCI_LOST`: the state heartbeat or managed ROS stack disappeared. The
  supervisor cleanly stops the managed process group and retries with
  backoff. If FCI is disabled, it remains in this retry loop rather than
  sending commands to the robot.

`robot_mode`, `current_errors`, and `control_command_success_rate` remain in
the status output for observation only. The supervisor does not issue error
recovery and does not stop or restart the stack because of those fields. The
robot's own libfranka and hardware safety behavior remains active.
