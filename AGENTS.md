# Agent Instructions for pacsim

Fork of Elbflorace's `pacsim` Formula Student Driverless simulator adapted for ROS 2 Jazzy. Read [README.md](README.md) and [doc/getting_started.md](doc/getting_started.md) for simulator features and configuration.

## Must-follow rules

- Treat `msg/*.msg` (`StampedScalar`, `Wheels`, `PerceptionDetections`, `Landmark`, `Track`, `GNSS`) and `srv/*.srv` as shared contracts consumed by `etdv_controller`, `etdv-pid-controller`, and `etdv_slam`; do not change message schemas without coordinating consumers.
- Preserve `config/*.yaml` (`mainConfig.yaml`, `vehicleModel.yaml`, `sensors.yaml`, `perception.yaml`, `lidar.yaml`) and `tracks/*.yaml` format compatibility (also read by `etdv_controller` and `etdv_webots`).
- Keep changes minimal relative to upstream structure, and never run `pacsim_node` concurrently with another `/clock` publisher.

## Read according to the task

- Setup & lidar model: [README.md](README.md), [doc/getting_started.md](doc/getting_started.md), [doc/lidar_algorithm.md](doc/lidar_algorithm.md).
- Config & launch: `config/*.yaml`, [launch/example.launch.py](launch/example.launch.py).

## Verification

Build `pacsim` (`colcon build --packages-select pacsim`), run `colcon test --packages-select pacsim --event-handlers console_direct+` + `colcon test-result --verbose`, or launch `ros2 launch pacsim example.launch.py` and verify `/clock` and `/pacsim/track/visualization`.
