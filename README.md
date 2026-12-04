# AutoFleet-Edge

## Demo and integrated version

![AutoFleet-Edge Gazebo simulation cover](assets/autofleet-edge-cover.jpg)

**Current recorded simulation walkthrough (30 seconds):** [Watch the MP4](assets/autofleet-edge-demo.mp4).

**Earlier alternate capture (42 seconds):** [Watch the preserved draft MP4](assets/autofleet-edge-demo-draft.mp4).

**Earlier controller demonstration:** [Open the original GitHub-hosted video](https://github.com/user-attachments/assets/27201d6c-e82b-4532-8220-4e403787ac76).

The local 42-second alternate/draft capture is preserved separately and is not presented as the final demo.

Latest integrated development: [AutoFleet-Edge physical AI integration branch](https://github.com/abhi1228-DAM/autofleet-edge/tree/feature/physical-ai-integration). The connected [RoboFix Edge 2.0 public repository](https://github.com/abhi1228-DAM/robofix-edge-2.0) now opens on the updated default branch; see its [SLAM + Nav2 runtime evidence](https://github.com/abhi1228-DAM/robofix-edge-2.0/blob/main/docs/PHYSICAL_AI_INTEGRATION.md).

A ROS 2 learning project that drives a simulated differential-drive vehicle to an `(x, y)` target using position feedback.

The current demo uses **ROS 2 Humble**, **Gazebo Fortress**, and **Python**, running in Docker on an **Apple silicon Mac**. It uses the checked-in `simulation/worlds/autofleet_single_robot.sdf` world with exactly one blue differential-drive robot and a ROS-Gazebo bridge.

## What works

- Choose `loading_bay` or `drop_off` by name, or supply explicit coordinates.
- Read the vehicle's position and orientation from odometry.
- Turn toward a target, move forward, and slow down near the destination.
- Send stop commands when the vehicle is within **0.10 m** of the target.
- Send stop commands on stale feedback, bridge loss, timeout, or Ctrl+C.
- Run a single-blue-robot Gazebo world with a 360-sample GPU LiDAR, four test obstacles and arena boundary walls.
- Bridge real simulated LaserScan messages and the simulation clock into ROS 2.
- Publish validated odometry-to-base and static base-to-LiDAR TF transforms.
- Prepare SLAM Toolbox and Nav2 launch/configuration files with a bounded, simulation-only speed profile.
- Run 17 offline pytest checks plus 16 controller self-tests.

The odometry-only coordinate controller remains the baseline. The LiDAR and TF layers are live-tested; SLAM mapping and Nav2 obstacle-aware navigation are not yet runtime-verified because the development container could not access the official ROS package repositories.

## How the controller works

1. Subscribe to `/model/vehicle_blue/odometry` (`nav_msgs/msg/Odometry`).
2. Calculate the distance and heading error to the requested target.
3. Publish forward and turning speeds to `/model/vehicle_blue/cmd_vel` (`geometry_msgs/msg/Twist`).
4. Repeat using new position feedback until the target is reached or a stopping condition occurs.

Target coordinates use the incoming odometry frame, observed as `vehicle_blue/odom`. They are not coordinates in a mapped environment. The controller does not control the final heading.

| Setting | Value |
| --- | --- |
| Arrival tolerance | 0.10 m |
| Maximum forward speed | 0.15 m/s |
| Maximum turn rate | 0.60 rad/s |
| Feedback freshness limit | 2 wall-clock seconds |
| Startup wait limit | 20 wall-clock seconds |
| Default motion timeout | 90 wall-clock seconds |

## Files

| File | Purpose |
| --- | --- |
| `autofleet_go_to.py` | Coordinate controller, safe-stop handling and offline controller tests. |
| `experiment_logger.py` | Records each completed controller run to `experiments/navigation_runs.csv`, including outcome, duration, path length, final odometry error, frame and sample count. |
| `test_experiment_logger.py` | Offline tests for experiment metric validation and CSV persistence. |
| `simulation/worlds/autofleet_single_robot.sdf` | Single-blue-robot Gazebo world shared with the RoboFix integration profile; odometry plugin baseline is 20 Hz. |
| `tests/test_single_robot_world.py` | Checks the single-robot world and DiffDrive configuration. |
| `ros2_ws/src/autofleet_navigation/` | ROS 2 package for the single-robot Gazebo/ROS bridge, odometry TF, LiDAR TF, SLAM Toolbox and Nav2 configuration. |
| `ros2_ws/src/autofleet_navigation/config/slam_toolbox.yaml` | Mapping-mode SLAM Toolbox configuration using the actual odometry and LiDAR frames. |
| `ros2_ws/src/autofleet_navigation/config/nav2_params.yaml` | Conservative Nav2 planner, controller and LiDAR costmap configuration. |
| `ros2_ws/src/autofleet_navigation/launch/` | Sensor/TF bringup and full SLAM/Nav2 launch files. |
| `tests/test_physical_ai_navigation.py` | Checks LiDAR SDF, arena obstacles, TF validation and launch/configuration consistency. |
| `ros_action_bridge.py` | Earlier experiment that publishes one `PoseStamped` goal to `/goal_pose`. It does not drive this demo. |
| `.devcontainer/` | Earlier development-container scaffold. The Mac workflow below uses a desktop image directly. |

The coordinate controller accepts targets through command-line arguments. It does not subscribe to `/goal_pose`; the earlier publisher uses a different frame (`map`) and has not been integrated with it.

## Named destinations

| Name | x (m) | y (m) |
| --- | --- | --- |
| `loading_bay` | 0.0 | 1.0 |
| `drop_off` | 1.5 | 1.0 |

These names are labels for coordinates in the vehicle's odometry frame. They do not add buildings to the world, create a map, or provide natural-language understanding. The pairs are stored in the `DESTINATIONS` dictionary near the top of `autofleet_go_to.py`.

List them from the repository directory without starting ROS or moving the vehicle:

```bash
python3 autofleet_go_to.py --list-destinations
```

Choose a name with `--destination`, or supply both `--x` and `--y`. Unknown names, incomplete coordinate pairs, and mixing the two target formats are rejected before ROS starts. The existing coordinate command remains available:

```bash
python3 /home/ubuntu/autofleet_go_to.py --x 0.0 --y 1.0
```

## Run on an Apple silicon Mac

Install and start [Docker Desktop for Mac](https://docs.docker.com/desktop/setup/install/mac-install/). Git is needed to clone this repository. Keep commands for the Mac and Ubuntu terminals separate as indicated below.

### 1. Download the project

In a **Mac Terminal**:

```bash
git clone https://github.com/abhi1228-DAM/autofleet-edge.git
cd autofleet-edge
```

### 2. Create the Ubuntu desktop container

For a **new setup**, run in the same Mac Terminal:

```bash
docker run -d \
  --name autofleet-desktop \
  --platform linux/arm64 \
  -p 127.0.0.1:6080:80 \
  --shm-size=1g \
  -e LIBGL_ALWAYS_SOFTWARE=1 \
  ghcr.io/tiryoh/ros2-desktop-vnc:humble
```

If this container already exists, use `docker start autofleet-desktop` instead of creating another one. Keep the existing container to retain its installed packages and copied files.

While still in the cloned repository directory, copy the controller into Ubuntu:

```bash
docker cp autofleet_go_to.py autofleet-desktop:/home/ubuntu/autofleet_go_to.py
docker cp experiment_logger.py autofleet-desktop:/home/ubuntu/experiment_logger.py
docker cp simulation/worlds/autofleet_single_robot.sdf autofleet-desktop:/home/ubuntu/autofleet_single_robot.sdf
```

Install the simulation packages once, using the Mac Terminal:

```bash
docker exec --user ubuntu autofleet-desktop sudo apt-get update
docker exec --user ubuntu autofleet-desktop sudo apt-get install -y ros-humble-ros-gz ros-humble-ros-gz-sim-demos
```

Open [http://127.0.0.1:6080](http://127.0.0.1:6080) in your Mac browser to see the Ubuntu desktop. The image's default password is `ubuntu` if requested.

### 3. Build the navigation support package

From a Mac Terminal:

```bash
docker exec --user ubuntu autofleet-desktop mkdir -p /home/ubuntu/autofleet_ws/src
docker cp ros2_ws/src/autofleet_navigation autofleet-desktop:/home/ubuntu/autofleet_ws/src/
docker exec --user ubuntu autofleet-desktop bash -lc '
  source /opt/ros/humble/setup.bash
  cd /home/ubuntu/autofleet_ws
  colcon build --symlink-install --packages-select autofleet_navigation
'
```

### 4. Start the single-robot sensor and TF layer

In a Mac Terminal:

```bash
docker exec -it --user ubuntu autofleet-desktop bash
```

Inside the container:

```bash
source /opt/ros/humble/setup.bash
source /home/ubuntu/autofleet_ws/install/setup.bash
ros2 launch autofleet_navigation physical_ai_sensors.launch.py
```

This starts the checked-in single-blue-robot world, the odometry/velocity/LiDAR/clock bridge, and the odometry and LiDAR TF publishers. It does not send a movement command. Keep this terminal running.

To verify the actual sensor stream in another sourced shell:

```bash
ros2 topic hz /model/vehicle_blue/odometry
ros2 topic hz /model/vehicle_blue/scan
ros2 topic echo --once /model/vehicle_blue/scan --field header
```

### 5. Drive the odometry-only baseline

Open a **second Mac Terminal window** and enter the container again:

```bash
docker exec -it --user ubuntu autofleet-desktop bash
source /opt/ros/humble/setup.bash
python3 /home/ubuntu/autofleet_go_to.py --destination loading_bay
```

Stop any earlier manual velocity publisher before running the controller. Use one blue-vehicle controller at a time.

For a named target, the program first prints `DESTINATION` with its coordinates. It then prints `WAITING`, `TARGET`, motion updates when needed, and finally `ARRIVED` or `STOPPED`. Watch the vehicle as well as the terminal. Ctrl+C requests cancellation and sends repeated zero-velocity commands.

After the first run finishes, try another target in the open area:

```bash
python3 /home/ubuntu/autofleet_go_to.py --destination drop_off
```

### 6. Check position feedback

In a sourced Ubuntu shell:

```bash
ros2 topic echo /model/vehicle_blue/odometry --once --field pose.pose.position
```

## Observed simulation results

On 2026-10-30, two named-destination commands run manually in the simulation reported `ARRIVED`. Both used the incoming `vehicle_blue/odom` frame.

| Destination | Target x, y (m) | Reported arrival x, y (m) | Reported target error |
| --- | --- | --- | --- |
| `loading_bay` | 0.000, 1.000 | -0.001, 0.965 | 0.035 m (3.5 cm) |
| `drop_off` | 1.500, 1.000 | 1.434, 0.997 | 0.066 m (6.6 cm) |

Terminal excerpts from those runs:

```text
DESTINATION loading_bay -> x=0.00, y=1.00 m
TARGET x=0.00, y=1.00 m in frame 'vehicle_blue/odom'
ARRIVED: x=-0.001, y=0.965; target error=0.035 m. Stopping.

DESTINATION drop_off -> x=1.50, y=1.00 m
TARGET x=1.50, y=1.00 m in frame 'vehicle_blue/odom'
ARRIVED: x=1.434, y=0.997; target error=0.066 m. Stopping.
```

Both reported errors were within the configured **10 cm arrival tolerance**. During the `drop_off` run, the controller first commanded a turn with zero forward speed, then forward motion, and reduced forward speed near the target.

These are individual observations based on the controller's odometry feedback. They do not establish repeatability or accuracy against an independent ground-truth measurement. An earlier coordinate-command run (`--x 0.0 --y 1.0`) reported a 0.037 m (3.7 cm) target error.

### Single-robot cross-project smoke test (2026-12-03)

AutoFleet-Edge was run against the single-blue-robot Gazebo world. The `loading_bay` target was reached according to the controller's 0.10 m odometry tolerance, and the completed run was imported by RoboFix AI.

| Metric | Observed value |
|---|---:|
| Controller outcome | `ARRIVED` |
| Final odometry target error | 0.0975 m |
| Duration | 8.9064 s |
| Estimated path length | 0.9043 m |
| Odometry samples | 73 |
| Post-run measured velocity | 0 m/s linear and 0 rad/s angular |
| RoboFix import | 1 valid run, 0 rejected rows |

This is one smoke test, not a repeatability study or a comparison against a baseline. The final error is odometry-derived; no independent ground-truth measurement or obstacle-avoidance test was performed.

The same live environment later reported 19.965 Hz odometry and 9.972 Hz LiDAR at a 1.0 median RTF. A 360-sample scan contained 346 finite returns; the nearest finite return in that sample was 2.0501 m. This confirms sensor transport and range data only, not SLAM or autonomous obstacle avoidance.

## LiDAR, TF, SLAM and Nav2 integration

The single-robot SDF includes a 360-sample GPU LiDAR configured for 10 Hz and a 0.15–10 m range. Four static obstacles and four arena walls provide a repeatable mapping scene. The ROS-Gazebo bridge exposes `/model/vehicle_blue/scan` and `/clock`; the `autofleet_navigation` package publishes odometry-to-base and base-to-LiDAR transforms.

The live integration check on 2026-12-03 measured 19.965 Hz odometry, 9.972 Hz LiDAR and a median Gazebo RTF of 1.0. One scan contained 360 samples, 346 finite returns and a nearest finite return of 2.0501 m. These are sensor observations from one simulated scene, not proof of mapping or obstacle avoidance.

SLAM Toolbox and Nav2 parameter files and launch orchestration are included in `ros2_ws/src/autofleet_navigation`. The full stack command, after installing `ros-humble-slam-toolbox` and `ros-humble-nav2-bringup`, is:

```bash
ros2 launch autofleet_navigation physical_ai_navigation.launch.py
```

The package repositories in the development container returned HTTP 403, so those runtime packages could not be installed. SLAM mapping, map saving, Nav2 planning and obstacle avoidance remain unverified. See [`docs/PHYSICAL_AI_NAVIGATION.md`](docs/PHYSICAL_AI_NAVIGATION.md) for the exact validation boundary and next steps.

## Experiment logging and research evaluation

The controller records a completed run after fresh odometry and a velocity subscriber are available. The CSV is appended inside the container at `/home/ubuntu/experiments/navigation_runs.csv` when the documented shell workflow is used. Each row contains the run ID, UTC timestamps, target and initial/final odometry positions, odometry frame, elapsed time, estimated path length, final target error, controller outcome and odometry sample count.

The logger measures odometry-derived values; it does not provide independent ground truth. A successful `ARRIVED` outcome is the controller's odometry-based arrival decision, not proof of obstacle avoidance, map-based localization or repeatable navigation. Compare multiple runs under controlled conditions before claiming an improvement.

RoboFix AI can import this CSV from the same `autofleet-desktop` container through its Research Bridge tab. The import is read-only and reports descriptive run statistics; it does not send commands to AutoFleet.

## Offline tests

From the repository directory, using Python 3.8 or later:

```bash
python3 autofleet_go_to.py --self-test
python3 -m pytest -q
```

All 16 controller self-tests and 17 pytest tests passed during development. The pytest suite includes experiment logging, single-robot world checks, LiDAR sensor configuration, TF validation and SLAM/Nav2 launch/configuration checks. They cover turning direction, angle wrapping, arrival, speed limits, quaternion handling, stopping decisions, and convergence in a simple motion model. They also check that named targets reach the controller with the correct coordinates, coordinate commands still work, invalid arguments are rejected before ROS starts, and listing destinations does not start ROS. ROS and Gazebo are not required for these tests; they do not test live message transport or obstacle handling.

## Troubleshooting

| Symptom | Check |
| --- | --- |
| `container ... is not running` | Run `docker start autofleet-desktop` in the Mac Terminal, then relaunch Gazebo before requesting movement. |
| `file 'diff' was not found` | Use `diff_drive.launch.py` with no space inside the filename. |
| `No such file or directory` for the controller | Repeat `docker cp` from the Mac directory containing `autofleet_go_to.py`. |
| `unrecognized arguments` for `--destination` or `--list-destinations` | Copy the updated script into the container; check the actual downloaded filename, which may have a suffix such as `-2`. Keep the container filename `/home/ubuntu/autofleet_go_to.py`. |
| `invalid choice` for a destination | Use `--list-destinations` and copy a name exactly, including its underscore. |
| No fresh odometry or velocity subscriber | Keep the demo launch process running and Gazebo unpaused. |
| `STALE_ODOMETRY` | Check whether Gazebo is paused, stalled, or running too slowly; resume it before rerunning. |
| Simulation time reset | Restart the controller after resetting the simulation. |
| No Gazebo window | Open the browser desktop and check that the launch shell has `DISPLAY=:1`. |

## Limitations and next steps

- The coordinate controller itself has no obstacle detection or path planning; it remains a clear-lane odometry baseline.
- The LiDAR and TF transport are verified, but SLAM Toolbox and Nav2 runtime packages could not be installed in the development container because its configured repositories returned HTTP 403.
- There is no verified saved map, map localization, Nav2 goal execution or obstacle-avoidance result yet.
- Stop commands require a running process and working transport; forcibly terminating the process or container prevents cleanup.
- Physical robots, natural-language task parsing, and multiple-robot operation have not been validated.

Planned improvements are repeated arrival measurements, sequences of named destinations, and integration with a navigation stack that can plan around obstacles.

## Credits

This is an AI-assisted learning project. The simulation world and ROS-Gazebo bridge are provided by [ROS-Gazebo's differential-drive demo](https://github.com/gazebosim/ros_gz/tree/humble/ros_gz_sim_demos). The Ubuntu desktop image is maintained by [Tiryoh](https://github.com/Tiryoh/docker-ros2-desktop-vnc).

The project-specific work is the coordinate controller, its offline checks, and the integration walkthrough. The goal is to understand and demonstrate ROS 2 feedback control before adding more features.
