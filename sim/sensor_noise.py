import math
import numpy as np


class GnssNoiseModel:
    """1st-order Gauss-Markov correlated GNSS position drift + velocity noise + HDOP spikes."""

    def __init__(self, rng: np.random.Generator, sigma_pos_m: float = 2.0, tau_s: float = 10.0):
        self.rng = rng
        self.sigma_pos_m = sigma_pos_m
        self.tau_s = tau_s
        self.bias_x = float(rng.normal(0.0, sigma_pos_m * 0.5))
        self.bias_y = float(rng.normal(0.0, sigma_pos_m * 0.5))
        self.next_gnss_ms = 0.0

    def step(self, now_ms: float, dt_s: float, near_obstacle: bool = False) -> tuple[bool, float, float, float, float, float]:
        # Evolve Gauss-Markov bias at 100 Hz
        alpha = math.exp(-dt_s / self.tau_s)
        innov_std = self.sigma_pos_m * math.sqrt(max(0.0, 1.0 - alpha * alpha))
        self.bias_x = alpha * self.bias_x + float(self.rng.normal(0.0, innov_std))
        self.bias_y = alpha * self.bias_y + float(self.rng.normal(0.0, innov_std))

        if now_ms + 1e-6 < self.next_gnss_ms:
            return False, 0.0, 0.0, 0.0, 0.0, 1.5

        # 5-10 Hz jitter (100-200 ms)
        self.next_gnss_ms = now_ms + float(self.rng.uniform(100.0, 160.0))
        hdop = float(self.rng.uniform(2.5, 4.5)) if near_obstacle else float(self.rng.uniform(0.9, 1.6))
        dx = self.bias_x + float(self.rng.normal(0.0, 0.35 * hdop))
        dy = self.bias_y + float(self.rng.normal(0.0, 0.35 * hdop))
        dvx = float(self.rng.normal(0.0, 0.15))
        dvy = float(self.rng.normal(0.0, 0.15))
        return True, dx, dy, dvx, dvy, hdop


class ImuNoiseModel:
    def __init__(self, rng: np.random.Generator):
        self.rng = rng
        self.accel_bias = float(rng.normal(0.0, 0.05))
        self.yaw_bias = float(rng.normal(0.0, 0.002))

    def sample(self, accel_long: float, accel_z: float, yaw_rate: float) -> tuple[float, float, float]:
        self.accel_bias += float(self.rng.normal(0.0, 0.001))
        self.yaw_bias += float(self.rng.normal(0.0, 0.0001))
        a_l = accel_long + self.accel_bias + float(self.rng.normal(0.0, 0.08))
        a_z = accel_z + float(self.rng.normal(0.0, 0.10))
        w_z = yaw_rate + self.yaw_bias + float(self.rng.normal(0.0, 0.006))
        return a_l, a_z, w_z


class BaroNoiseModel:
    def __init__(self, rng: np.random.Generator):
        self.rng = rng
        self.drift = float(rng.normal(0.0, 0.3))

    def sample(self, alt_m: float) -> float:
        self.drift += float(self.rng.normal(0.0, 0.002))
        return alt_m + self.drift + float(self.rng.normal(0.0, 0.35))
