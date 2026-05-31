import numpy as np


class Analytics:
    """Calculates and stores performance metrics for the SLAM simulation."""

    def __init__(self):
        self.localization_errors: list[float] = []
        self.mapping_errors: list[float] = []
        self.time_steps: list[float] = []
        self.covariance_norms: list[float] = []

    def update(
        self,
        t: float,
        robot_gt: np.ndarray,
        robot_est: np.ndarray,
        world_gt,
        ekf_mu: np.ndarray,
        ekf_Sigma: np.ndarray,
        ekf_map: dict,
    ):
        """Update metrics for the current time step."""
        self.time_steps.append(t)

        # Localization error (Euclidean distance)
        loc_err = np.linalg.norm(robot_gt[:2] - robot_est[:2])
        self.localization_errors.append(loc_err)

        # Robot covariance norm
        self.covariance_norms.append(np.linalg.norm(ekf_Sigma[:3, :3]))

        # Average mapping error
        map_errs = []
        for lid, idx in ekf_map.items():
            if lid in world_gt.landmarks:
                gt_lm = world_gt.landmarks[lid]
                est_lm = ekf_mu[idx : idx + 2]
                map_errs.append(np.linalg.norm(np.array([gt_lm.x, gt_lm.y]) - est_lm))

        if map_errs:
            self.mapping_errors.append(np.mean(map_errs))
        else:
            self.mapping_errors.append(0.0)

    def get_summary(self) -> dict:
        """Return a summary of performance metrics."""
        return {
            "final_rmse_loc": np.sqrt(np.mean(np.square(self.localization_errors))),
            "final_rmse_map": np.sqrt(np.mean(np.square(self.mapping_errors))),
            "max_loc_error": np.max(self.localization_errors),
            "mean_cov_norm": np.mean(self.covariance_norms),
        }
