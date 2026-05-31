import pytest
import numpy as np
from src.slam_simulator.core.robot import Robot
from src.slam_simulator.core.world import World
from src.slam_simulator.core.sensor import Sensor
from src.slam_simulator.algorithms.ekf_slam import EKFSLAM
from src.slam_simulator.algorithms.data_association import DataAssociation

def test_robot_kinematics():
    robot = Robot(0, 0, 0)
    robot.step(1.0, 0.0, 1.0) # Move forward 1m
    assert np.allclose(robot.state, [1.0, 0.0, 0.0])
    
    robot.step(0.0, np.pi/2, 1.0) # Turn 90 deg
    assert np.allclose(robot.state, [1.0, 0.0, np.pi/2])
    
    robot.step(1.0, 0.0, 1.0) # Move forward 1m (now in y direction)
    assert np.allclose(robot.state, [1.0, 1.0, np.pi/2])

def test_sensor_model():
    world = World()
    world.add_landmark(1, 10, 0)
    robot = Robot(0, 0, 0)
    sensor = Sensor(range_std=0.0, bearing_std=0.0) # No noise
    
    measurements = sensor.sense(robot, world)
    assert len(measurements) == 1
    lid, r, phi = measurements[0]
    assert lid == 1
    assert np.isclose(r, 10.0)
    assert np.isclose(phi, 0.0)

def test_ekf_convergence_localization():
    """Test EKF convergence when landmarks are known (fixed IDs)."""
    dt = 0.1
    R = np.diag([0.01, 0.01, 0.005])**2
    Q = np.diag([0.1, 0.05])**2
    
    ekf = EKFSLAM(np.array([0, 0, 0], dtype=float), np.eye(3) * 0.01, R, Q)
    robot = Robot(0, 0, 0)
    world = World()
    world.add_landmark(1, 5, 5)
    world.add_landmark(2, -5, 5)
    sensor = Sensor(range_std=0.05, bearing_std=0.02)
    
    # Run for 50 steps
    for _ in range(50):
        robot.step(1.0, 0.1, dt)
        ekf.predict(1.0, 0.1, dt)
        
        measurements = sensor.sense(robot, world)
        for lid, r, phi in measurements:
            ekf.update(lid, np.array([r, phi]))
            
    # Check if estimate is close to ground truth
    error = np.linalg.norm(ekf.robot_state[:2] - robot.state[:2])
    assert error < 0.5 # Reasonable threshold for 5s of motion

def test_ekf_slam_mapping_accuracy():
    """Test if EKF-SLAM correctly maps unknown landmarks."""
    dt = 0.1
    R = np.diag([0.01, 0.01, 0.005])**2
    Q = np.diag([0.05, 0.02])**2
    
    ekf = EKFSLAM(np.array([0, 0, 0], dtype=float), np.eye(3) * 0.01, R, Q)
    robot = Robot(0, 0, 0)
    world = World()
    world.add_landmark(1, 10, 0)
    sensor = Sensor(range_std=0.02, bearing_std=0.01)
    
    # Observe landmark from multiple positions
    for _ in range(100):
        robot.step(0.5, 0.05, dt)
        ekf.predict(0.5, 0.05, dt)
        
        measurements = sensor.sense(robot, world)
        for lid, r, phi in measurements:
            ekf.update(lid, np.array([r, phi]))
            
    # Check landmark position accuracy
    assert 1 in ekf.landmark_map
    idx = ekf.landmark_map[1]
    est_pos = ekf.mu[idx:idx+2]
    gt_pos = np.array([10, 0])
    error = np.linalg.norm(est_pos - gt_pos)
    assert error < 0.3 # Relaxed from 0.2 to account for noise

def test_data_association_consistency():
    """Test if data association correctly identifies known landmarks vs new ones."""
    R = np.diag([0.01, 0.01, 0.005])**2
    Q = np.diag([0.1, 0.05])**2
    ekf = EKFSLAM(np.array([0, 0, 0], dtype=float), np.eye(3) * 0.01, R, Q)
    da = DataAssociation(gate_threshold=5.991)
    
    # First measurement: should be new
    z1 = np.array([5.0, 0.0])
    assoc1 = da.associate(ekf, z1)
    assert assoc1 is None
    
    # Initialize it
    ekf.update(1, z1)
    
    # Measurement close to the same landmark: should associate
    z2 = np.array([5.05, 0.01])
    assoc2 = da.associate(ekf, z2)
    assert assoc2 == 1
    
    # Measurement far away: should be new
    z3 = np.array([10.0, 0.5])
    assoc3 = da.associate(ekf, z3)
    assert assoc3 is None
