import csv
import os
import tempfile
import unittest

from experiment_logger import ExperimentRecorder


class ExperimentRecorderTests(unittest.TestCase):

    def setUp(self):
        self.temp_dir = tempfile.TemporaryDirectory()
        self.csv_path = os.path.join(
            self.temp_dir.name, "navigation_runs.csv"
        )

    def tearDown(self):
        self.temp_dir.cleanup()

    def test_records_navigation_metrics(self):
        recorder = ExperimentRecorder(
            goal=(3, 4),
            initial_pose=(0, 0),
            frame="odom",
            csv_path=self.csv_path,
            started_at=10.0,
        )

        recorder.add_pose((3, 0))
        recorder.add_pose((3, 4))

        row = recorder.finish(
            final_pose=(3, 4),
            outcome="ARRIVED",
            ended_at=12.0,
        )

        self.assertEqual(row["duration_s"], 2.0)
        self.assertEqual(row["path_length_m"], 7.0)
        self.assertEqual(row["final_error_m"], 0.0)
        self.assertEqual(row["odometry_samples"], 3)
        self.assertEqual(row["outcome"], "ARRIVED")

    def test_csv_header_and_row_are_written(self):
        recorder = ExperimentRecorder(
            goal=(1, 1),
            initial_pose=(0, 0),
            frame="odom",
            csv_path=self.csv_path,
            started_at=5.0,
        )

        recorder.finish((1, 1), "ARRIVED", ended_at=6.0)

        with open(self.csv_path, newline="", encoding="utf-8") as file:
            rows = list(csv.DictReader(file))

        self.assertEqual(len(rows), 1)
        self.assertEqual(rows[0]["outcome"], "ARRIVED")
        self.assertEqual(rows[0]["odometry_frame"], "odom")

    def test_multiple_runs_append_without_duplicate_headers(self):
        for _ in range(2):
            recorder = ExperimentRecorder(
                goal=(1, 1),
                initial_pose=(0, 0),
                frame="odom",
                csv_path=self.csv_path,
                started_at=1.0,
            )
            recorder.finish((1, 1), "ARRIVED", ended_at=2.0)

        with open(self.csv_path, encoding="utf-8") as file:
            lines = file.readlines()

        self.assertEqual(len(lines), 3)

    def test_rejects_non_finite_coordinates(self):
        with self.assertRaises(ValueError):
            ExperimentRecorder(
                goal=(float("nan"), 1),
                initial_pose=(0, 0),
                frame="odom",
                csv_path=self.csv_path,
            )

    def test_rejects_missing_frame(self):
        with self.assertRaises(ValueError):
            ExperimentRecorder(
                goal=(1, 1),
                initial_pose=(0, 0),
                frame="",
                csv_path=self.csv_path,
            )

    def test_rejects_samples_after_finish(self):
        recorder = ExperimentRecorder(
            goal=(1, 1),
            initial_pose=(0, 0),
            frame="odom",
            csv_path=self.csv_path,
            started_at=1.0,
        )
        recorder.finish((0, 0), "CANCELLED", ended_at=2.0)

        with self.assertRaises(RuntimeError):
            recorder.add_pose((1, 1))

    def test_rejects_duplicate_finish(self):
        recorder = ExperimentRecorder(
            goal=(1, 1),
            initial_pose=(0, 0),
            frame="odom",
            csv_path=self.csv_path,
            started_at=1.0,
        )
        recorder.finish((0, 0), "CANCELLED", ended_at=2.0)

        with self.assertRaises(RuntimeError):
            recorder.finish((0, 0), "CANCELLED", ended_at=3.0)

    def test_rejects_end_time_before_start(self):
        recorder = ExperimentRecorder(
            goal=(1, 1),
            initial_pose=(0, 0),
            frame="odom",
            csv_path=self.csv_path,
            started_at=10.0,
        )

        with self.assertRaises(ValueError):
            recorder.finish((0, 0), "ERROR", ended_at=9.0)


if __name__ == "__main__":
    unittest.main(verbosity=2)
