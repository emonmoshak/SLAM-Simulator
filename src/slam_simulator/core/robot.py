import numpy as np
from ..utils.math import normalize_angle

class Robot:
    """Differential drive robot kinematics and state."""
    def __init__(self, x: float = 0.0, y: float = 0.0, theta: float = 0.0):
        # State: [x, y, theta]
        self.state = np.array([x, y, theta], dtype=float)
        
    def step(self, v: float, w: float, dt: float):
        """Update robot state based on linear and angular velocity."""
        # Simple differential drive kinematics (unicycle model approximation)
        self.state[0] += v * np.cos(self.state[2]) * dt
        self.state[1] += v * np.sin(self.state[2]) * dt
        self.state[2] += w * dt
        self.state[2] = normalize_angle(self.state[2])

    @property
    def x(self) -> float:
        return self.state[0]

    @property
    def y(self) -> float:
        return self.state[1]

    @property
    def theta(self) -> float:
        return self.state[2]
