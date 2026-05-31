import numpy as np
import matplotlib.pyplot as plt
from matplotlib.patches import Ellipse
from src.slam_simulator.core.world import World
from src.slam_simulator.core.robot import Robot
from src.slam_simulator.core.sensor import Sensor
from src.slam_simulator.algorithms.ekf_slam import EKFSLAM
from src.slam_simulator.algorithms.data_association import DataAssociation


def plot_covariance_ellipse(ax, mean, cov, color, n_std=3.0, **kwargs):
    """Plot an n-std covariance ellipse."""
    vals, vecs = np.linalg.eigh(cov)
    order = vals.argsort()[::-1]
    vals, vecs = vals[order], vecs[:, order]
    theta = np.degrees(np.arctan2(*vecs[:, 0][::-1]))
    width, height = 2 * n_std * np.sqrt(vals)
    ell = Ellipse(
        xy=mean,
        width=width,
        height=height,
        angle=theta,
        edgecolor=color,
        facecolor="none",
        **kwargs,
    )
    return ax.add_patch(ell)


def main():
    # Simulation parameters
    dt = 0.1
    total_time = 50.0
    v = 1.0
    w = 0.2

    # Noise parameters
    R = np.diag([0.01, 0.01, 0.005]) ** 2  # Process noise
    Q = np.diag([0.1, 0.05]) ** 2  # Measurement noise

    # Initialize Core
    world = World()
    # Add some landmarks
    landmarks = [
        (1, 5, 5),
        (2, 5, -5),
        (3, -5, 5),
        (4, -5, -5),
        (5, 8, 0),
        (6, -8, 0),
        (7, 0, 8),
        (8, 0, -8),
    ]
    for lid, lx, ly in landmarks:
        world.add_landmark(lid, lx, ly)

    robot = Robot(0, 0, 0)
    sensor = Sensor(range_std=0.1, bearing_std=0.05, max_range=10.0)

    # Initialize EKF
    initial_state = np.array([0, 0, 0], dtype=float)
    initial_cov = np.eye(3) * 0.01
    ekf = EKFSLAM(initial_state, initial_cov, R, Q)
    data_assoc = DataAssociation()

    # Visualization setup
    plt.ion()
    fig, ax = plt.subplots(figsize=(10, 10))
    ax.set_xlim(-15, 15)
    ax.set_ylim(-15, 15)
    ax.set_aspect("equal")
    ax.grid(True)

    # Plot ground truth landmarks
    gt_lms = np.array([[lm.x, lm.y] for lm in world.get_landmarks()])
    ax.scatter(gt_lms[:, 0], gt_lms[:, 1], c="g", marker="*", label="GT Landmarks")

    robot_path_gt = []
    robot_path_est = []

    next_landmark_id = 100  # For new discoveries if using data association

    for i in range(int(total_time / dt)):
        # 1. Prediction (Ground Truth)
        robot.step(v, w, dt)
        robot_path_gt.append([robot.x, robot.y])

        # 2. EKF Prediction
        ekf.predict(v, w, dt)

        # 3. Sensing
        measurements = sensor.sense(robot, world)

        # 4. EKF Update
        for lid, r, phi in measurements:
            z = np.array([r, phi])

            # For Phase 1, we can use lid directly to test SLAM correctness,
            # or use data association to test the matching logic.
            # Using data association here:
            assoc_id = data_assoc.associate(ekf, z)

            if assoc_id is None:
                # Initialize new landmark with a unique ID
                ekf.update(next_landmark_id, z)
                next_landmark_id += 1
            else:
                ekf.update(assoc_id, z)

        robot_path_est.append([ekf.robot_state[0], ekf.robot_state[1]])

        # 5. Visualization
        if i % 5 == 0:
            ax.cla()
            ax.set_xlim(-15, 15)
            ax.set_ylim(-15, 15)
            ax.set_aspect("equal")
            ax.grid(True)

            # GT Landmarks
            ax.scatter(
                gt_lms[:, 0], gt_lms[:, 1], c="g", marker="*", label="GT Landmarks"
            )

            # Paths
            path_gt = np.array(robot_path_gt)
            path_est = np.array(robot_path_est)
            ax.plot(path_gt[:, 0], path_gt[:, 1], "g--", alpha=0.5, label="GT Path")
            ax.plot(path_est[:, 0], path_est[:, 1], "b-", label="Est Path")

            # Robot state and covariance
            ax.scatter(ekf.mu[0], ekf.mu[1], c="b", marker="o")
            plot_covariance_ellipse(ax, ekf.mu[:2], ekf.Sigma[:2, :2], "b", alpha=0.3)

            # Estimated Landmarks and covariance
            for lid, idx in ekf.landmark_map.items():
                mx, my = ekf.mu[idx], ekf.mu[idx + 1]
                ax.scatter(mx, my, c="r", marker="x")
                plot_covariance_ellipse(
                    ax,
                    [mx, my],
                    ekf.Sigma[idx : idx + 2, idx : idx + 2],
                    "r",
                    alpha=0.3,
                )

            ax.legend()
            plt.pause(0.01)

    plt.ioff()
    plt.show()


if __name__ == "__main__":
    main()
