from PyQt6.QtWidgets import (QWidget, QVBoxLayout, QHBoxLayout, QGroupBox, 
                             QSlider, QLabel, QPushButton)
from PyQt6.QtCore import Qt

class ControlPanel(QWidget):
    def __init__(self):
        super().__init__()
        layout = QVBoxLayout(self)
        
        # Simulation Controls
        sim_group = QGroupBox("Simulation")
        sim_layout = QVBoxLayout(sim_group)
        self.start_btn = QPushButton("Start")
        self.reset_btn = QPushButton("Reset")
        sim_layout.addWidget(self.start_btn)
        sim_layout.addWidget(self.reset_btn)
        layout.addWidget(sim_group)
        
        # Robot Controls
        robot_group = QGroupBox("Robot Control")
        robot_layout = QVBoxLayout(robot_group)
        
        self.v_slider = QSlider(Qt.Orientation.Horizontal)
        self.v_slider.setRange(0, 200) # 0 to 2.0 m/s
        self.v_slider.setValue(100)
        self.v_label = QLabel("Linear Vel: 1.0 m/s")
        self.v_slider.valueChanged.connect(lambda v: self.v_label.setText(f"Linear Vel: {v/100:.1f} m/s"))
        
        self.w_slider = QSlider(Qt.Orientation.Horizontal)
        self.w_slider.setRange(-100, 100) # -1.0 to 1.0 rad/s
        self.w_slider.setValue(20)
        self.w_label = QLabel("Angular Vel: 0.2 rad/s")
        self.w_slider.valueChanged.connect(lambda v: self.w_label.setText(f"Angular Vel: {v/100:.1f} rad/s"))
        
        robot_layout.addWidget(self.v_label)
        robot_layout.addWidget(self.v_slider)
        robot_layout.addWidget(self.w_label)
        robot_layout.addWidget(self.w_slider)
        layout.addWidget(robot_group)
        
        layout.addStretch()

    def get_v(self) -> float:
        return self.v_slider.value() / 100.0

    def get_w(self) -> float:
        return self.w_slider.value() / 100.0
