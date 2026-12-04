# Physical AI navigation integration

This document separates the features that have been exercised in Gazebo from the SLAM/Nav2 configuration that is prepared but not yet runtime-verified.

## Verified in the shared simulation

- One blue differential-drive robot; no green robot is spawned.
- A 360-sample GPU LiDAR with a configured 10 Hz update rate and 0.15–10 m range.
- Four static test obstacles and four arena boundary walls.
- ROS-Gazebo bridges for blue odometry, blue velocity commands, LiDAR `LaserScan`, and `/clock`.
- Dynamic TF from the actual odometry message's parent/child frame IDs.
- Static TF from `vehicle_blue/chassis` to `vehicle_blue/lidar_link`.
- The RoboFix dashboard reads the current scan and renders valid measured returns.

The live check on 2026-12-03 observed 19.965 Hz odometry, 9.972 Hz LiDAR, a 1.0 median Gazebo real-time factor, 360 scan samples, 346 finite returns and a nearest finite return of 2.0501 m. These are measurements from one running simulated scene, not independent ground truth or an obstacle-avoidance benchmark.

## Build the ROS 2 package

Inside the `autofleet-desktop` container:

```bash
source /opt/ros/humble/setup.bash
mkdir -p /home/ubuntu/autofleet_ws/src
```

From the Mac repository directory, copy the package:

```bash
docker cp ros2_ws/src/autofleet_navigation autofleet-desktop:/home/ubuntu/autofleet_ws/src/
```

Then build it inside the container:

```bash
docker exec --user ubuntu autofleet-desktop bash -lc '
  source /opt/ros/humble/setup.bash
  cd /home/ubuntu/autofleet_ws
  colcon build --symlink-install --packages-select autofleet_navigation
'
```

## Start the verified sensor and TF layer

```bash
docker exec -it --user ubuntu autofleet-desktop bash
source /opt/ros/humble/setup.bash
source /home/ubuntu/autofleet_ws/install/setup.bash
ros2 launch autofleet_navigation physical_ai_sensors.launch.py
```

This starts the checked-in Gazebo world, the ROS-Gazebo bridge, the odometry TF broadcaster and the static LiDAR transform. It sends no movement command.

To verify the sensor stream:

```bash
ros2 topic hz /model/vehicle_blue/scan
ros2 topic echo --once /model/vehicle_blue/scan --field header
ros2 topic echo --once /clock
```

## SLAM Toolbox and Nav2 configuration

The package includes:

- `config/slam_toolbox.yaml`: mapping mode, `map`/`vehicle_blue/odom`/`vehicle_blue/chassis` frames and the real LiDAR topic.
- `config/nav2_params.yaml`: a rectangular robot footprint, global and rolling local costmaps, LiDAR obstacle layers, inflation, NavFn planning and Regulated Pure Pursuit control.
- `launch/physical_ai_navigation.launch.py`: full Gazebo, bridge, TF, SLAM Toolbox and Nav2 launch orchestration.

The intended full-stack command, after the ROS packages are available, is:

```bash
ros2 launch autofleet_navigation physical_ai_navigation.launch.py
```

Required runtime packages include `ros-humble-slam-toolbox` and `ros-humble-nav2-bringup`. Installation was attempted in the development container but the configured package repositories returned HTTP 403 responses. Those binaries could not be installed or run in this session. Therefore **SLAM mapping, map saving, Nav2 planning, obstacle avoidance and autonomous recovery are not claimed as working yet**. The launch/configuration source is present and statically tested, but it needs a successful package installation followed by live integration tests.

Do not disable package-signature or TLS checks to work around repository errors. Restore access to the official ROS 2 package repositories first.

## Navigation safety envelope

The prepared Nav2 configuration is simulation-only and deliberately conservative:

- Desired forward speed: 0.12 m/s.
- Reverse motion disabled.
- Regulated Pure Pursuit collision detection enabled.
- LiDAR obstacle marking and ray clearing configured in both costmaps.
- Recovery behaviors limited to spin and wait; no automatic reverse maneuver.
- The robot footprint is configured from the current 2.0 m × 1.0 m chassis dimensions.

These settings are configuration values, not a safety certification. Do not connect this unvalidated stack to a physical robot.

## Next validation sequence

1. Install SLAM Toolbox and Nav2 from the official ROS 2 repositories.
2. Launch the full stack in the checked-in Gazebo arena.
3. Verify the complete TF tree and map topic before moving the simulated robot.
4. Build and save a map using the simulated LiDAR.
5. Test Nav2 goals around each static obstacle at low speed.
6. Repeat each route under controlled initial conditions and compare against the original odometry-only controller.
7. Report success rate, final pose error, path length, duration, minimum obstacle clearance and failure/recovery counts. Do not claim learning or improvement without those comparisons.
