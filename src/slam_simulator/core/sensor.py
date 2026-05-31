import numpy as np
from .world import World
from .robot import Robot
from ..utils.math import normalize_angle

class Sensor:
    """Range-bearing sensor simulation."""
    def __init__(self, range_std: float = 0.1, bearing_std: float = 0.05, max_range: float = 10.0):
        self.range_std = range_std
        self.bearing_std = bearing_std
        self.max_range = max_range

    def sense(self, robot: Robot, world: World) -> list[tuple[int, float, float]]:
        """
        Simulate sensing landmarks in the world.
        Returns a list of (id, range, bearing) with noise.
        """
        measurements = []
        rx, ry, rtheta = robot.x, robot.y, robot.theta

        for landmark in world.get_landmarks():
            dx = landmark.x - rx
            dy = landmark.y - ry
            
            dist = np.sqrt(dx**2 + dy**2)
            
            if dist <= self.max_range:
                # Add noise
                z_range = dist + np.random.normal(0, self.range_std)
                
                # Relative bearing
                bearing = np.arctan2(dy, dx) - rtheta
                z_bearing = normalize_angle(bearing + np.random.normal(0, self.bearing_std))
                
                measurements.append((landmark.id, z_range, z_bearing))
                
        return measurements
