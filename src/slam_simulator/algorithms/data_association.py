import numpy as np
from ..utils.math import normalize_angle


def mahalanobis_distance(z: np.ndarray, z_hat: np.ndarray, S: np.ndarray) -> float:
    """Calculate the squared Mahalanobis distance."""
    y = z - z_hat
    y[1] = normalize_angle(y[1])
    return y.T @ np.linalg.inv(S) @ y


class DataAssociation:
    """Handles data association for SLAM."""

    def __init__(
        self, gate_threshold: float = 5.991
    ):  # 5.991 is for 2 DOF at 0.05 alpha
        self.gate_threshold = gate_threshold

    def associate(self, ekf, z: np.ndarray) -> int | None:
        """
        Associate a measurement z with an existing landmark.
        Returns the landmark_id if found, else None.
        """
        best_id = None
        min_dist = float("inf")

        rx, ry, rtheta = ekf.mu[0], ekf.mu[1], ekf.mu[2]

        # Optimization: only check landmarks within a reasonable range
        for landmark_id, idx in ekf.landmark_map.items():
            mx, my = ekf.mu[idx], ekf.mu[idx + 1]
            dx, dy = mx - rx, my - ry
            q = dx**2 + dy**2

            # Simple distance-based gating before expensive Mahalanobis
            if q > 400.0:  # 20m range heuristic
                continue

            sqrt_q = np.sqrt(q)

            z_hat = np.array([sqrt_q, normalize_angle(np.arctan2(dy, dx) - rtheta)])

            # Jacobian H
            H_low = (
                np.array(
                    [
                        [-sqrt_q * dx, -sqrt_q * dy, 0, sqrt_q * dx, sqrt_q * dy],
                        [dy, -dx, -q, -dy, dx],
                    ]
                )
                / q
            )

            n = len(ekf.mu)
            H = np.zeros((2, n))
            H[:, :3] = H_low[:, :3]
            H[:, idx : idx + 2] = H_low[:, 3:]

            S = H @ ekf.Sigma @ H.T + ekf.Q
            dist = mahalanobis_distance(z, z_hat, S)

            if dist < self.gate_threshold and dist < min_dist:
                min_dist = dist
                best_id = landmark_id

        return best_id
