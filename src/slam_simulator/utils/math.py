import numpy as np


def normalize_angle(angle: float) -> float:
    """Normalize angle to [-pi, pi]."""
    return (angle + np.pi) % (2 * np.pi) - np.pi


def wrap_angle(angle: np.ndarray) -> np.ndarray:
    """Wrap angles in an array to [-pi, pi]."""
    return (angle + np.pi) % (2 * np.pi) - np.pi
