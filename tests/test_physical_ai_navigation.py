import math
import sys
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).parents[1]
PACKAGE = ROOT / "ros2_ws" / "src" / "autofleet_navigation"
sys.path.insert(0, str(PACKAGE))
from autofleet_navigation.tf_bridge_core import normalize_transform


class TestPhysicalAINavigation(unittest.TestCase):
    def setUp(self):
        self.world = ET.parse(ROOT / "simulation" / "worlds" / "autofleet_single_robot.sdf").getroot().find("world")

    def test_world_has_one_diff_drive_robot_and_a_real_gpu_lidar(self):
        robots = [m for m in self.world.findall("model") if m.find("plugin[@name='gz::sim::systems::DiffDrive']") is not None]
        self.assertEqual([m.get("name") for m in robots], ["vehicle_blue"])
        sensor = robots[0].find("link[@name='lidar_link']/sensor[@type='gpu_lidar']")
        self.assertIsNotNone(sensor)
        self.assertEqual(sensor.findtext("topic"), "/model/vehicle_blue/scan")
        self.assertEqual(sensor.findtext("lidar/scan/horizontal/samples"), "360")
        self.assertEqual(sensor.findtext("update_rate"), "10")

    def test_sensor_system_and_static_obstacle_course_are_present(self):
        self.assertIsNotNone(self.world.find("plugin[@name='ignition::gazebo::systems::Sensors']"))
        obstacles = [m for m in self.world.findall("model") if (m.get("name") or "").startswith("obstacle_")]
        self.assertEqual(len(obstacles), 4)
        self.assertTrue(all(m.findtext("static") == "true" for m in obstacles))

    def test_odometry_tf_validation_normalizes_quaternion(self):
        result = normalize_transform(
            "vehicle_blue/odom", "vehicle_blue/chassis",
            {"x": 1, "y": 2, "z": 0},
            {"x": 0, "y": 0, "z": 0, "w": 2},
        )
        self.assertEqual(result["parent_frame"], "vehicle_blue/odom")
        self.assertEqual(result["child_frame"], "vehicle_blue/chassis")
        self.assertEqual(result["rotation"]["w"], 1.0)

    def test_odometry_tf_rejects_bad_frames_and_non_finite_pose(self):
        with self.assertRaises(ValueError):
            normalize_transform("map", "map", {"x": 0, "y": 0, "z": 0}, {"x": 0, "y": 0, "z": 0, "w": 1})
        with self.assertRaises(ValueError):
            normalize_transform("odom", "base", {"x": math.nan, "y": 0, "z": 0}, {"x": 0, "y": 0, "z": 0, "w": 1})

    def test_slam_and_nav2_configs_share_the_real_robot_frames_and_scan_topic(self):
        slam = (PACKAGE / "config" / "slam_toolbox.yaml").read_text(encoding="utf-8")
        nav2 = (PACKAGE / "config" / "nav2_params.yaml").read_text(encoding="utf-8")
        for token in ("vehicle_blue/odom", "vehicle_blue/chassis", "/model/vehicle_blue/scan"):
            self.assertIn(token, slam)
            self.assertIn(token, nav2)
        self.assertIn("use_collision_detection: true", nav2)
        self.assertIn("allow_reversing: false", nav2)

    def test_launch_file_is_syntax_valid_and_starts_sensor_bridge(self):
        launch_files = [PACKAGE / "launch" / "physical_ai_sensors.launch.py", PACKAGE / "launch" / "physical_ai_navigation.launch.py"]
        for launch in launch_files:
            compile(launch.read_text(encoding="utf-8"), str(launch), "exec")
        sensors = (PACKAGE / "launch" / "physical_ai_sensors.launch.py").read_text(encoding="utf-8")
        navigation = (PACKAGE / "launch" / "physical_ai_navigation.launch.py").read_text(encoding="utf-8")
        self.assertIn("sensor_msgs/msg/LaserScan[ignition.msgs.LaserScan", sensors)
        self.assertIn("rosgraph_msgs/msg/Clock[ignition.msgs.Clock", sensors)
        self.assertIn("odom_tf_broadcaster", sensors)
        self.assertIn("static_transform_publisher", sensors)
        self.assertIn("navigation_launch.py", navigation)
        self.assertIn("start_nav2", navigation)


if __name__ == "__main__":
    unittest.main()
