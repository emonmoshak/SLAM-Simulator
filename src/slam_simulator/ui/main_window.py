import sys
from PyQt6.QtWidgets import (QApplication, QMainWindow, QWidget, QVBoxLayout, 
                             QHBoxLayout, QGroupBox, QSlider, QLabel, QPushButton)
from PyQt6.QtCore import Qt, QTimer
import numpy as np
from matplotlib.backends.backend_qtagg import FigureCanvasQTAgg as FigureCanvas
from matplotlib.figure import Figure
from .canvas import SimulationCanvas
from .widgets.controls import ControlPanel
from .widgets.analytics_panel import AnalyticsPanel
from ..core.world import World
from ..core.robot import Robot
from ..core.sensor import Sensor
from ..algorithms.ekf_slam import EKFSLAM
from ..algorithms.data_association import DataAssociation
from ..utils.config import get_default_config
from ..utils.analytics import Analytics

class MainWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("SLAM Simulator - Professional Dashboard")
        self.setMinimumSize(1200, 800)
        
        self.config = get_default_config()
        self.init_simulation()
        self.init_ui()
        
        self.timer = QTimer()
        self.timer.timeout.connect(self.update_simulation)
        self.is_running = False

    def init_simulation(self):
        self.world = World()
        # Benchmark map (Small: 10 landmarks)
        landmarks = [
            (1, 5, 5), (2, 5, -5), (3, -5, 5), (4, -5, -5),
            (5, 8, 0), (6, -8, 0), (7, 0, 8), (8, 0, -8),
            (9, 12, 12), (10, -12, -12)
        ]
        for lid, lx, ly in landmarks:
            self.world.add_landmark(lid, lx, ly)
            
        self.robot = Robot(*self.config.robot.initial_pose)
        self.sensor = Sensor(
            range_std=self.config.sensor.range_std,
            bearing_std=self.config.sensor.bearing_std,
            max_range=self.config.sensor.max_range
        )
        
        R = np.diag([self.config.ekf.process_noise_v, 
                     self.config.ekf.process_noise_v, 
                     self.config.ekf.process_noise_w])**2
        Q = np.diag([self.config.sensor.range_std, 
                     self.config.sensor.bearing_std])**2
        
        self.ekf = EKFSLAM(self.robot.state.copy(), 
                           np.eye(3) * self.config.ekf.initial_cov_diag, 
                           R, Q)
        self.data_assoc = DataAssociation(gate_threshold=self.config.ekf.gate_threshold)
        self.analytics = Analytics()
        self.time = 0.0
        self.next_landmark_id = 100

    def init_ui(self):
        central_widget = QWidget()
        self.setCentralWidget(central_widget)
        main_layout = QHBoxLayout(central_widget)
        
        # Left Panel: Controls
        self.control_panel = ControlPanel()
        self.control_panel.start_btn.clicked.connect(self.toggle_simulation)
        self.control_panel.reset_btn.clicked.connect(self.reset_simulation)
        main_layout.addWidget(self.control_panel, 1)
        
        # Center Panel: Simulation Canvas
        self.canvas = SimulationCanvas(self.world)
        main_layout.addWidget(self.canvas, 3)
        
        # Right Panel: Analytics
        self.analytics_panel = AnalyticsPanel()
        main_layout.addWidget(self.analytics_panel, 1)

    def toggle_simulation(self):
        if self.is_running:
            self.timer.stop()
            self.control_panel.start_btn.setText("Start")
        else:
            self.timer.start(int(self.config.dt * 1000))
            self.control_panel.start_btn.setText("Pause")
        self.is_running = not self.is_running

    def reset_simulation(self):
        self.timer.stop()
        self.is_running = False
        self.control_panel.start_btn.setText("Start")
        self.init_simulation()
        self.canvas.reset()
        self.analytics_panel.reset()
        self.canvas.draw_world(self.world)

    def update_simulation(self):
        v = self.control_panel.get_v()
        w = self.control_panel.get_w()
        dt = self.config.dt
        
        # 1. Prediction
        self.robot.step(v, w, dt)
        self.ekf.predict(v, w, dt)
        
        # 2. Sensing & Update
        measurements = self.sensor.sense(self.robot, self.world)
        for lid, r, phi in measurements:
            z = np.array([r, phi])
            assoc_id = self.data_assoc.associate(self.ekf, z)
            if assoc_id is None:
                self.ekf.update(self.next_landmark_id, z)
                self.next_landmark_id += 1
            else:
                self.ekf.update(assoc_id, z)
        
        self.time += dt
        
        # 3. Analytics
        self.analytics.update(self.time, self.robot.state, self.ekf.robot_state,
                              self.world, self.ekf.mu, self.ekf.Sigma, self.ekf.landmark_map)
        
        # 4. UI Update
        self.canvas.update_data(self.robot.state, self.ekf)
        self.analytics_panel.update_metrics(self.analytics.get_summary())
        self.analytics_panel.update_plots(self.analytics)

def main():
    app = QApplication(sys.argv)
    window = MainWindow()
    window.show()
    sys.exit(app.exec())
