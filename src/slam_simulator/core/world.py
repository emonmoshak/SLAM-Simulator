from dataclasses import dataclass
import numpy as np

@dataclass
class Landmark:
    """Representation of a landmark in the 2D environment."""
    id: int
    x: float
    y: float

class World:
    """Manages the 2D environment and landmarks."""
    def __init__(self):
        self.landmarks: dict[int, Landmark] = {}

    def add_landmark(self, id: int, x: float, y: float):
        """Add a landmark to the world."""
        self.landmarks[id] = Landmark(id, x, y)

    def get_landmarks(self) -> list[Landmark]:
        """Return all landmarks in the world."""
        return list(self.landmarks.values())
