import csv
import math
import os
import time
import uuid
from datetime import datetime, timezone


CSV_FIELDS = [
    "run_id",
    "started_at_utc",
    "ended_at_utc",
    "goal_x_m",
    "goal_y_m",
    "initial_x_m",
    "initial_y_m",
    "final_x_m",
    "final_y_m",
    "odometry_frame",
    "duration_s",
    "path_length_m",
    "final_error_m",
    "outcome",
    "odometry_samples",
]


def _xy(pose):
    if pose is None or len(pose) < 2:
        raise ValueError("A valid x/y pose is required.")

    x, y = float(pose[0]), float(pose[1])

    if not math.isfinite(x) or not math.isfinite(y):
        raise ValueError("Pose coordinates must be finite.")

    return x, y


class ExperimentRecorder:
    """Collect navigation metrics and append one completed run to CSV."""

    def __init__(
        self,
        goal,
        initial_pose,
        frame,
        csv_path=None,
        started_at=None,
    ):
        self.goal = _xy(goal)
        self.initial = _xy(initial_pose)
        self.last_position = self.initial

        if not frame:
            raise ValueError("Odometry frame is required.")

        self.frame = str(frame)
        if csv_path is None:
            csv_path = os.environ.get("AUTOFLEET_EXPERIMENT_LOG")
        if not csv_path:
            csv_path = os.path.join(
                os.path.expanduser("~"), "experiments", "navigation_runs.csv"
            )
        self.csv_path = os.fspath(csv_path)
        self.started_at = time.monotonic() if started_at is None else float(started_at)

        if not math.isfinite(self.started_at):
            raise ValueError("Start time must be finite.")

        self.started_at_utc = datetime.now(timezone.utc).isoformat()
        self.run_id = uuid.uuid4().hex
        self.path_length = 0.0
        self.samples = 1
        self.finished = False

    def add_pose(self, pose):
        if self.finished:
            raise RuntimeError("Cannot add samples after finishing a run.")

        position = _xy(pose)

        self.path_length += math.hypot(
            position[0] - self.last_position[0],
            position[1] - self.last_position[1],
        )

        self.last_position = position
        self.samples += 1

    def finish(self, final_pose, outcome, ended_at=None):
        if self.finished:
            raise RuntimeError("This run has already been saved.")

        final = _xy(final_pose)

        if not outcome:
            raise ValueError("An outcome label is required.")

        end_time = time.monotonic() if ended_at is None else float(ended_at)

        if not math.isfinite(end_time) or end_time < self.started_at:
            raise ValueError("End time must be finite and not precede start time.")

        row = {
            "run_id": self.run_id,
            "started_at_utc": self.started_at_utc,
            "ended_at_utc": datetime.now(timezone.utc).isoformat(),
            "goal_x_m": self.goal[0],
            "goal_y_m": self.goal[1],
            "initial_x_m": self.initial[0],
            "initial_y_m": self.initial[1],
            "final_x_m": final[0],
            "final_y_m": final[1],
            "odometry_frame": self.frame,
            "duration_s": round(end_time - self.started_at, 4),
            "path_length_m": round(self.path_length, 4),
            "final_error_m": round(
                math.hypot(final[0] - self.goal[0], final[1] - self.goal[1]), 4
            ),
            "outcome": str(outcome),
            "odometry_samples": self.samples,
        }

        directory = os.path.dirname(self.csv_path)
        if directory:
            os.makedirs(directory, exist_ok=True)

        write_header = not os.path.exists(self.csv_path) or os.path.getsize(self.csv_path) == 0

        with open(self.csv_path, "a", newline="", encoding="utf-8") as csv_file:
            writer = csv.DictWriter(csv_file, fieldnames=CSV_FIELDS)
            if write_header:
                writer.writeheader()
            writer.writerow(row)

        self.finished = True
        return row
