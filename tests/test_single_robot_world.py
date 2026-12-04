import xml.etree.ElementTree as ET
from pathlib import Path
import unittest


WORLD = Path(__file__).parents[1] / "simulation" / "worlds" / "autofleet_single_robot.sdf"


class SingleRobotWorldTests(unittest.TestCase):
    def setUp(self):
        self.root = ET.parse(WORLD).getroot()
        self.world = self.root.find("world")

    def test_world_contains_exactly_one_blue_robot(self):
        models = self.world.findall("model")
        names = [model.get("name") for model in models]
        robots = [name for name in names if name and name.startswith("vehicle_")]
        self.assertEqual(robots, ["vehicle_blue"])
        self.assertNotIn("vehicle_green", names)

    def test_blue_robot_exposes_expected_diff_drive_topics_and_rate(self):
        robot = self.world.find("model[@name='vehicle_blue']")
        self.assertIsNotNone(robot)
        plugin = robot.find("plugin[@name='gz::sim::systems::DiffDrive']")
        self.assertIsNotNone(plugin)
        self.assertEqual(plugin.findtext("odom_publish_frequency"), "20")
        self.assertEqual(plugin.findtext("left_joint"), "left_wheel_joint")
        self.assertEqual(plugin.findtext("right_joint"), "right_wheel_joint")

    def test_world_is_named_for_existing_robofix_telemetry_profile(self):
        self.assertEqual(self.world.get("name"), "diff_drive")


if __name__ == "__main__":
    unittest.main()
