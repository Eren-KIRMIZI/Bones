"""3D Linear/Extended Kalman Filter (EKF) state estimator with GPS-denied dead-reckoning fallback.

Pure NumPy module (no ROS dependency) suitable for SITL, CI unit tests, and
live telemetry health monitoring (industry-aligned GNC / Navigation pattern).

State vector (9-dim, world ENU frame):
    x = [px, py, pz, vx, vy, vz, bax, bay, baz]^T
where:
    p  = position (m)
    v  = linear velocity (m/s)
    ba = accelerometer bias (m/s^2)

Measurements:
    - GPS/GNSS position update (px, py, pz) with configurable R_gps.
    - Barometer altitude update (pz) with configurable R_baro.
    - Optional velocity update (vx, vy, vz) (e.g., optical flow in GPS-denied flight).
    - Tracks innovation residual norm, covariance trace, and GPS-denied outage mode.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
import numpy as np


@dataclass
class EstimatorSnapshot:
    pos: tuple[float, float, float]
    vel: tuple[float, float, float]
    accel_bias: tuple[float, float, float]
    pos_std_m: float
    innovation_m: float
    gps_healthy: bool
    gps_outage_s: float
    mode: str  # "FUSED_GPS", "GPS_DENIED_BARO", "DEAD_RECKONING"


class EkfStateEstimator:
    """9-state ENU Kalman Filter fusing IMU acceleration, GNSS, barometer, and optical flow."""

    def __init__(
        self,
        initial_pos: tuple[float, float, float] = (0.0, 0.0, 0.36),
        accel_noise: float = 0.18,
        bias_rw: float = 0.004,
        gps_std_xy: float = 0.45,
        gps_std_z: float = 0.75,
        baro_std_z: float = 0.25,
        flow_std_xy: float = 0.22,
        gps_timeout_s: float = 1.2,
    ) -> None:
        self.x = np.zeros(9, dtype=np.float64)
        self.x[0:3] = np.asarray(initial_pos, dtype=np.float64)
        self.P = np.diag([0.5, 0.5, 0.4, 0.8, 0.8, 0.5, 0.08, 0.08, 0.08]).astype(np.float64)

        self.accel_noise = float(accel_noise)
        self.bias_rw = float(bias_rw)
        self.R_gps = np.diag([gps_std_xy ** 2, gps_std_xy ** 2, gps_std_z ** 2])
        self.R_baro = np.array([[baro_std_z ** 2]], dtype=np.float64)
        self.R_flow = np.diag([flow_std_xy ** 2, flow_std_xy ** 2])
        self.gps_timeout_s = float(gps_timeout_s)

        self._t = 0.0
        self._last_gps_t = 0.0
        self._last_baro_t = -10.0
        self._last_innovation_m = 0.0

    def reset(self, pos: tuple[float, float, float] = (0.0, 0.0, 0.36)) -> None:
        self.x[:] = 0.0
        self.x[0:3] = np.asarray(pos, dtype=np.float64)
        self.P = np.diag([0.5, 0.5, 0.4, 0.8, 0.8, 0.5, 0.08, 0.08, 0.08]).astype(np.float64)
        self._t = 0.0
        self._last_gps_t = 0.0
        self._last_baro_t = -10.0
        self._last_innovation_m = 0.0

    def predict(self, accel_world: tuple[float, float, float], dt: float) -> None:
        """Propagate state using world-frame linear acceleration (gravity already removed)."""
        dt = float(max(0.001, min(0.25, dt)))
        self._t += dt
        ax, ay, az = accel_world
        u = np.array([ax, ay, az], dtype=np.float64) - self.x[6:9]

        # State transition matrix F
        F = np.eye(9, dtype=np.float64)
        F[0, 3] = dt
        F[1, 4] = dt
        F[2, 5] = dt
        F[0, 6] = -0.5 * dt * dt
        F[1, 7] = -0.5 * dt * dt
        F[2, 8] = -0.5 * dt * dt
        F[3, 6] = -dt
        F[4, 7] = -dt
        F[5, 8] = -dt

        # Nonlinear/kinematic state propagation
        self.x[0:3] += self.x[3:6] * dt + 0.5 * u * (dt * dt)
        self.x[3:6] += u * dt

        # Process noise covariance Q
        q_a = self.accel_noise ** 2
        q_b = self.bias_rw ** 2
        Q = np.zeros((9, 9), dtype=np.float64)
        Q[0, 0] = Q[1, 1] = Q[2, 2] = 0.25 * (dt ** 4) * q_a
        Q[3, 3] = Q[4, 4] = Q[5, 5] = (dt ** 2) * q_a
        Q[6, 6] = Q[7, 7] = Q[8, 8] = dt * q_b

        self.P = F @ self.P @ F.T + Q
        # Keep symmetric positive semi-definite numerically
        self.P = 0.5 * (self.P + self.P.T)

    def _joseph_update(self, H: np.ndarray, z: np.ndarray, R: np.ndarray, max_maha: float = 0.0) -> bool:
        y = z - H @ self.x
        S = H @ self.P @ H.T + R
        if max_maha > 0.0:
            try:
                maha = float(math.sqrt(max(0.0, float(y.T @ np.linalg.solve(S, y)))))
            except np.linalg.LinAlgError:
                return False
            if maha > max_maha:
                return False
        K = np.linalg.solve(S, H @ self.P).T
        self.x = self.x + K @ y
        I_KH = np.eye(9, dtype=np.float64) - K @ H
        self.P = I_KH @ self.P @ I_KH.T + K @ R @ K.T
        self.P = 0.5 * (self.P + self.P.T)
        self._last_innovation_m = float(np.linalg.norm(y))
        return True

    def update_gps(self, pos: tuple[float, float, float], gate_sigma: float = 6.5) -> bool:
        H = np.zeros((3, 9), dtype=np.float64)
        H[0:3, 0:3] = np.eye(3, dtype=np.float64)
        z = np.asarray(pos, dtype=np.float64)
        accepted = self._joseph_update(H, z, self.R_gps, max_maha=gate_sigma)
        if accepted:
            self._last_gps_t = self._t
        return accepted

    def update_baro(self, alt_m: float) -> bool:
        H = np.zeros((1, 9), dtype=np.float64)
        H[0, 2] = 1.0
        z = np.array([float(alt_m)], dtype=np.float64)
        ok = self._joseph_update(H, z, self.R_baro)
        if ok:
            self._last_baro_t = self._t
        return ok

    def update_optical_flow(self, vx: float, vy: float) -> bool:
        """Velocity aiding (e.g. downward camera optical flow during GPS-denied flight)."""
        H = np.zeros((2, 9), dtype=np.float64)
        H[0, 3] = 1.0
        H[1, 4] = 1.0
        z = np.array([float(vx), float(vy)], dtype=np.float64)
        return self._joseph_update(H, z, self.R_flow)

    def snapshot(self) -> EstimatorSnapshot:
        outage = max(0.0, self._t - self._last_gps_t)
        gps_ok = outage <= self.gps_timeout_s
        baro_ok = (self._t - self._last_baro_t) <= 1.0
        if gps_ok:
            mode = "FUSED_GPS"
        elif baro_ok:
            mode = "GPS_DENIED_BARO"
        else:
            mode = "DEAD_RECKONING"
        pos_std = math.sqrt(max(0.0, float(self.P[0, 0] + self.P[1, 1] + self.P[2, 2])))
        return EstimatorSnapshot(
            pos=(round(float(self.x[0]), 3), round(float(self.x[1]), 3), round(float(self.x[2]), 3)),
            vel=(round(float(self.x[3]), 3), round(float(self.x[4]), 3), round(float(self.x[5]), 3)),
            accel_bias=(round(float(self.x[6]), 4), round(float(self.x[7]), 4), round(float(self.x[8]), 4)),
            pos_std_m=round(pos_std, 3),
            innovation_m=round(self._last_innovation_m, 3),
            gps_healthy=gps_ok,
            gps_outage_s=round(outage, 2),
            mode=mode,
        )
