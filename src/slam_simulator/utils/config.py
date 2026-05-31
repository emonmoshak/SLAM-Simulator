from pydantic import BaseModel, Field


class RobotConfig(BaseModel):
    v_max: float = 2.0
    w_max: float = 1.0
    initial_pose: list[float] = Field(default_factory=lambda: [0.0, 0.0, 0.0])


class SensorConfig(BaseModel):
    range_std: float = 0.1
    bearing_std: float = 0.05
    max_range: float = 10.0


class EKFConfig(BaseModel):
    process_noise_v: float = 0.1
    process_noise_w: float = 0.05
    initial_cov_diag: float = 0.1
    gate_threshold: float = 5.991


class SimulationConfig(BaseModel):
    dt: float = 0.1
    total_time: float = 100.0
    robot: RobotConfig = RobotConfig()
    sensor: SensorConfig = SensorConfig()
    ekf: EKFConfig = EKFConfig()


def get_default_config() -> SimulationConfig:
    return SimulationConfig()
