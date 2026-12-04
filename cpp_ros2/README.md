# ROS 2 intersection follower in C++

This package implements the Team NSSUR intersection follower in C++17 for ROS 2 Humble. I tested the C++17 follower on the vehicle. The package retains the message interfaces of the earlier follower.

The node consumes a path, terminal-segment metadata and optional guide corrections. It preserves the path stamp in steering solutions, checks both source and receipt freshness, and publishes a valid flag, steering angle, solution packet, control snapshot and diagnostics. The ROS loop and the steering calculation share the C++ implementation in [steering_core.hpp](steering_core.hpp).

## Build and integration test

In a ROS 2 Humble workspace with `nlohmann-json3-dev` and `python3-yaml` installed, run these commands from the repository root.

```sh
source /opt/ros/humble/setup.bash
colcon build --base-paths cpp_ros2 --packages-select nssur_cpp_follower
source install/setup.bash
python3 cpp_ros2/check_ros_topics.py nssur-autonomous-vehicle-source.zip
```

The test starts the archived Python node and the C++ node with the archive’s vehicle parameters, including the rear-axle frame. Both receive the same ROS messages on localhost and publish to separate test topics. A second profile enables guide correction in `base_link`. The test compares all seven output topics for straight and curved paths, path expiry and recovery, duplicate timestamps, terminal segments, guide corrections, malformed metadata and invalid frames. These are ROS integration cases using generated paths. The vehicle records in the project archive describe the earlier vehicle setup.
