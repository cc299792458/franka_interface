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
