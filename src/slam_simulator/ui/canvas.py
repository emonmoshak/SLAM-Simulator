import numpy as np
from matplotlib.backends.backend_qtagg import FigureCanvasQTAgg as FigureCanvas
from matplotlib.figure import Figure
from matplotlib.patches import Ellipse


class SimulationCanvas(FigureCanvas):
    def __init__(self, world):
        self.fig = Figure(figsize=(8, 8), dpi=100)
        super().__init__(self.fig)
        self.ax = self.fig.add_subplot(111)
        self.ax.set_aspect("equal")
        self.ax.grid(True)
        self.ax.set_facecolor("#1e1e1e")
        self.fig.patch.set_facecolor("#1e1e1e")
        self.ax.tick_params(colors="white")

        self.gt_path_x, self.gt_path_y = [], []
        self.est_path_x, self.est_path_y = [], []

        self.draw_world(world)

    def draw_world(self, world):
        self.ax.cla()
        self.ax.set_xlim(-20, 20)
        self.ax.set_ylim(-20, 20)
        self.ax.grid(True, color="#444444")

        lms = np.array([[lm.x, lm.y] for lm in world.get_landmarks()])
        self.ax.scatter(
            lms[:, 0], lms[:, 1], c="lime", marker="*", s=100, label="GT Landmarks"
        )
        self.draw()

    def update_data(self, robot_gt, ekf):
        self.gt_path_x.append(robot_gt[0])
        self.gt_path_y.append(robot_gt[1])
        self.est_path_x.append(ekf.robot_state[0])
        self.est_path_y.append(ekf.robot_state[1])

        self.ax.cla()
        self.ax.set_xlim(-20, 20)
        self.ax.set_ylim(-20, 20)
        self.ax.grid(True, color="#444444")

        # Paths
        self.ax.plot(self.gt_path_x, self.gt_path_y, "g--", alpha=0.5)
        self.ax.plot(self.est_path_x, self.est_path_y, "cyan")

        # Robot
        self.ax.scatter(ekf.mu[0], ekf.mu[1], c="cyan", marker="o", s=50)
        self.plot_ellipse(ekf.mu[:2], ekf.Sigma[:2, :2], "cyan")

        # Map
        for lid, idx in ekf.landmark_map.items():
            mx, my = ekf.mu[idx], ekf.mu[idx + 1]
            self.ax.scatter(mx, my, c="red", marker="x", s=50)
            self.plot_ellipse([mx, my], ekf.Sigma[idx : idx + 2, idx : idx + 2], "red")

        self.draw()

    def plot_ellipse(self, mean, cov, color, n_std=3.0):
        vals, vecs = np.linalg.eigh(cov)
        order = vals.argsort()[::-1]
        vals, vecs = vals[order], vecs[:, order]
        theta = np.degrees(np.arctan2(*vecs[:, 0][::-1]))
        width, height = 2 * n_std * np.sqrt(np.maximum(vals, 0))
        ell = Ellipse(
            xy=mean,
            width=width,
            height=height,
            angle=theta,
            edgecolor=color,
            facecolor="none",
            alpha=0.5,
        )
        self.ax.add_patch(ell)

    def reset(self):
        self.gt_path_x, self.gt_path_y = [], []
        self.est_path_x, self.est_path_y = [], []
