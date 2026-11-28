# NSSUR Autonomous Vehicle Control

Control and integration source from Team NSSUR's 2026 student autonomous vehicle. I led the electrical and software group and worked on sensor integration, vehicle control, the controller interface PCB, and vehicle testing.

ROS 2 integrates camera, LiDAR, GNSS, and IMU inputs with the path-following and control software. A CAN link connects the control stack to two STM32F439 projects for steering, braking, drive control, and wheel-speed measurement.

## Source layout

| Directory | Contents |
| --- | --- |
| `src/` | Five ROS 2 packages for lane detection, tracking and following, traffic lights, and LiDAR obstacle handling |
| `scripts/` | Runtime orchestration, GNSS and IMU handling, path-following logic, replay, diagnostics, and regression tests |
| `config/` | Vehicle, sensor, and navigation configuration from the archived workspace |
| `stm32/` | Actuator and drive-controller application source, CubeMX project files, and linker scripts |
| `research/gnss_imu_intersection_sim/` | Offline GNSS/IMU intersection simulation |
| `tools/traffic_arrow_offline/` | Offline traffic-arrow evaluation source and tests |

## Engineering and verification

- Replayed recorded sensor data to reproduce intermittent path loss and revised path history and update association. Added a guard against initial opposite-direction steering and checked the corresponding wheel response on the vehicle.
- Used K-City recordings to build and test paths and tune Pure Pursuit. Real-vehicle pretests exercised straight driving, intersection turns, a restart after a three-second stop, and a signalized intersection.
- Maintained separate checks for replay, simulation, and physical hardware. The official event braking test was a separate outcome from the earlier pretests.

## Reproducing the project

This is a source snapshot from the November 2026 project archive. ROS 2 runtime launches depend on the original hardware, local configuration, and external model assets. STM32 projects require the corresponding CubeMX libraries and middleware. The snapshot includes test sources and configuration, with recorded runs and generated build files held separately. Python and shell syntax were checked during preparation.
