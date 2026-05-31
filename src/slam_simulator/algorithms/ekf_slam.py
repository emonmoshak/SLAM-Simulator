import numpy as np
from ..utils.math import normalize_angle

class EKFSLAM:
    """Extended Kalman Filter for SLAM with unknown landmarks."""
    def __init__(self, initial_state: np.ndarray, initial_cov: np.ndarray, 
                 R: np.ndarray, Q: np.ndarray):
        """
        initial_state: [x, y, theta]
        initial_cov: 3x3 covariance matrix
        R: Process noise covariance (3x3)
        Q: Measurement noise covariance (2x2)
        """
        # Full state: [x, y, theta, m1x, m1y, m2x, m2y, ...]
        self.mu = initial_state.copy()
        self.Sigma = initial_cov.copy()
        self.R = R
        self.Q = Q
        
        # Map from landmark ID to index in the state vector
        self.landmark_map: dict[int, int] = {}

    @property
    def robot_state(self) -> np.ndarray:
        return self.mu[:3]

    @property
    def map_state(self) -> np.ndarray:
        return self.mu[3:]

    def predict(self, v: float, w: float, dt: float):
        """Prediction step based on motion model."""
        x, y, theta = self.mu[0], self.mu[1], self.mu[2]
        
        # Predicted state (only robot state changes)
        self.mu[0] = x + v * np.cos(theta) * dt
        self.mu[1] = y + v * np.sin(theta) * dt
        self.mu[2] = normalize_angle(theta + w * dt)
        
        # Jacobian of motion model G_t w.r.t robot state
        G_robot = np.eye(3)
        G_robot[0, 2] = -v * np.sin(theta) * dt
        G_robot[1, 2] = v * np.cos(theta) * dt
        
        # Full Jacobian G_t
        n = len(self.mu)
        G = np.eye(n)
        G[:3, :3] = G_robot
        
        # Process noise mapping F_x
        F_x = np.zeros((n, 3))
        F_x[:3, :3] = np.eye(3)
        
        # Sigma = G * Sigma * G.T + F_x * R * F_x.T
        self.Sigma = G @ self.Sigma @ G.T
        self.Sigma[:3, :3] += self.R

    def update(self, landmark_id: int, z: np.ndarray):
        """Update step for a single measurement z = [range, bearing]."""
        if landmark_id not in self.landmark_map:
            self._initialize_landmark(landmark_id, z)
            return

        idx = self.landmark_map[landmark_id]
        
        # Estimated landmark position
        mx, my = self.mu[idx], self.mu[idx+1]
        rx, ry, rtheta = self.mu[0], self.mu[1], self.mu[2]
        
        dx = mx - rx
        dy = my - ry
        q = dx**2 + dy**2
        sqrt_q = np.sqrt(q)
        
        # Expected measurement z_hat
        z_hat = np.array([sqrt_q, normalize_angle(np.arctan2(dy, dx) - rtheta)])
        
        # Jacobian H_t
        # H_low is the 2x5 Jacobian w.r.t [rx, ry, rtheta, mx, my]
        H_low = np.array([
            [-sqrt_q*dx, -sqrt_q*dy, 0,  sqrt_q*dx,  sqrt_q*dy],
            [dy,         -dx,       -q, -dy,         dx]
        ]) / q
        
        # Full Jacobian H
        n = len(self.mu)
        H = np.zeros((2, n))
        H[:, :3] = H_low[:, :3]
        H[:, idx:idx+2] = H_low[:, 3:]
        
        # Innovation (measurement residual)
        y = z - z_hat
        y[1] = normalize_angle(y[1])
        
        # Kalman Gain K
        S = H @ self.Sigma @ H.T + self.Q
        K = self.Sigma @ H.T @ np.linalg.inv(S)
        
        # Update state and covariance
        self.mu = self.mu + K @ y
        self.mu[2] = normalize_angle(self.mu[2])
        self.Sigma = (np.eye(n) - K @ H) @ self.Sigma

    def _initialize_landmark(self, landmark_id: int, z: np.ndarray):
        """Add a new landmark to the state vector and covariance matrix."""
        r, phi = z[0], z[1]
        rx, ry, rtheta = self.mu[0], self.mu[1], self.mu[2]
        
        # Landmark position in global frame
        mx = rx + r * np.cos(rtheta + phi)
        my = ry + r * np.sin(rtheta + phi)
        
        # Augment state
        self.mu = np.append(self.mu, [mx, my])
        
        # Augment covariance
        n = len(self.mu)
        new_Sigma = np.zeros((n, n))
        new_Sigma[:-2, :-2] = self.Sigma
        
        # Jacobian of landmark position w.r.t [rx, ry, rtheta, r, phi]
        # m = [rx + r*cos(rtheta+phi), ry + r*sin(rtheta+phi)]
        cos_tp = np.cos(rtheta + phi)
        sin_tp = np.sin(rtheta + phi)
        
        G_m_robot = np.array([
            [1, 0, -r * sin_tp],
            [0, 1,  r * cos_tp]
        ])
        
        G_m_z = np.array([
            [cos_tp, -r * sin_tp],
            [sin_tp,  r * cos_tp]
        ])
        
        # Sigma_mm = G_m_robot * Sigma_robot * G_m_robot.T + G_m_z * Q * G_m_z.T
        Sigma_robot = self.Sigma[:3, :3]
        Sigma_mm = G_m_robot @ Sigma_robot @ G_m_robot.T + G_m_z @ self.Q @ G_m_z.T
        
        # Sigma_rm = Sigma_robot * G_m_robot.T
        Sigma_rm = self.Sigma[:, :3] @ G_m_robot.T
        
        new_Sigma[-2:, -2:] = Sigma_mm
        new_Sigma[:-2, -2:] = Sigma_rm
        new_Sigma[-2:, :-2] = Sigma_rm.T
        
        self.Sigma = new_Sigma
        self.landmark_map[landmark_id] = n - 2
