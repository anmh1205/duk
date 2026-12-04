# DUK Robot

`robot/` contains the design and implementation areas belonging to the physical DUK robot.

| Directory | Scope |
| --- | --- |
| `hardware/mechanical/` | Source CAD, mechanical drawings and manufacturing exports |
| `hardware/electronics/` | PCB projects, system power, wiring and component libraries |
| `software/core/` | Floating-base mechanics, four-bar kinematics and generic LQR |
| `software/ros2_ws/` | ROS 2 integration |
| `software/firmware/` | Embedded software |
| `simulation/` | Simulation worlds and scenarios |
| `config/` | Physical, controller and calibration data |

The directories reserve engineering ownership; their contents determine which subsystems are implemented.

`duk_description` and `duk_gazebo` use the canonical leg geometry to generate the
[static Gazebo preview and RViz cut-loop tree](../docs/development/simulation-preview.md).

[Repository layout](../docs/architecture/repository-layout.md) · [Hardware documents](../docs/hardware/README.md) · [Software documents](../docs/software/README.md).
