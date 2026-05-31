import json
import csv
import numpy as np


def export_to_json(file_path: str, data: dict):
    """Export data to a JSON file."""

    # Convert numpy arrays to lists for JSON serialization
    def convert(obj):
        if isinstance(obj, np.ndarray):
            return obj.tolist()
        if isinstance(obj, (np.float32, np.float64)):
            return float(obj)
        if isinstance(obj, dict):
            return {k: convert(v) for k, v in obj.items()}
        if isinstance(obj, list):
            return [convert(i) for i in obj]
        return obj

    with open(file_path, "w") as f:
        json.dump(convert(data), f, indent=4)


def export_trajectory_csv(file_path: str, time_steps, gt_path, est_path):
    """Export ground truth and estimated trajectories to CSV."""
    with open(file_path, "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["time", "gt_x", "gt_y", "est_x", "est_y"])
        for i in range(len(time_steps)):
            writer.writerow(
                [
                    time_steps[i],
                    gt_path[i][0],
                    gt_path[i][1],
                    est_path[i][0],
                    est_path[i][1],
                ]
            )
