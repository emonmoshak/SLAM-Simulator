from PyQt6.QtWidgets import QWidget, QVBoxLayout, QGroupBox, QLabel
from matplotlib.backends.backend_qtagg import FigureCanvasQTAgg as FigureCanvas
from matplotlib.figure import Figure
import numpy as np

class AnalyticsPanel(QWidget):
    def __init__(self):
        super().__init__()
        layout = QVBoxLayout(self)
        
        # Metrics Group
        metrics_group = QGroupBox("Metrics")
        metrics_layout = QVBoxLayout(metrics_group)
        self.rmse_loc_label = QLabel("RMSE Loc: 0.00")
        self.rmse_map_label = QLabel("RMSE Map: 0.00")
        self.lm_count_label = QLabel("Landmarks: 0")
        metrics_layout.addWidget(self.rmse_loc_label)
        metrics_layout.addWidget(self.rmse_map_label)
        metrics_layout.addWidget(self.lm_count_label)
        layout.addWidget(metrics_group)
        
        # Live Plots
        self.fig = Figure(figsize=(5, 4), dpi=100)
        self.canvas = FigureCanvas(self.fig)
        self.ax = self.fig.add_subplot(111)
        self.ax.set_title("Localization Error")
        self.ax.set_xlabel("Time (s)")
        self.ax.set_ylabel("Error (m)")
        self.fig.tight_layout()
        layout.addWidget(self.canvas)
        
        layout.addStretch()

    def update_metrics(self, summary: dict):
        self.rmse_loc_label.setText(f"RMSE Loc: {summary['final_rmse_loc']:.2f}")
        self.rmse_map_label.setText(f"RMSE Map: {summary['final_rmse_map']:.2f}")

    def update_plots(self, analytics):
        self.lm_count_label.setText(f"Landmarks: {len(analytics.mapping_errors)}")
        self.ax.cla()
        self.ax.set_title("Localization Error")
        self.ax.plot(analytics.time_steps, analytics.localization_errors, 'cyan')
        self.ax.set_facecolor('#1e1e1e')
        self.fig.patch.set_facecolor('#1e1e1e')
        self.ax.tick_params(colors='white')
        self.ax.xaxis.label.set_color('white')
        self.ax.yaxis.label.set_color('white')
        self.ax.title.set_color('white')
        self.canvas.draw()

    def reset(self):
        self.ax.cla()
        self.canvas.draw()
