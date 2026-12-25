"""Pure-Python following velocity controller and anti-blur step-rotate search controller."""

import math
from typing import Tuple


def compute_follow_cmd(
    target_x_m: float,
    target_z_m: float,
    desired_distance_m: float = 0.80,
    distance_deadband_m: float = 0.08,
    lateral_deadband_m: float = 0.05,
    kp_linear: float = 0.45,
    kp_angular: float = 1.40,
    max_linear_x: float = 0.28,
    max_angular_z: float = 0.85,
) -> Tuple[float, float]:
    """Compute (linear_x, angular_z) from camera-frame (X right, Z forward).

    Enforces no-reverse safety rule: linear_x >= 0.0 always.
    """
    dist_err = float(target_z_m) - float(desired_distance_m)
    if dist_err <= distance_deadband_m:
        linear_x = 0.0
    else:
        linear_x = min(max_linear_x, max(0.0, kp_linear * dist_err))

    # In camera optical frame, +X is right -> robot must turn right (negative angular.z).
    if abs(target_x_m) <= lateral_deadband_m:
        angular_z = 0.0
    else:
        # Normalize lateral offset by depth for smoother turning at varying distances
        angle_err = math.atan2(float(target_x_m), max(0.25, float(target_z_m)))
        raw_w = -kp_angular * angle_err
        angular_z = max(-max_angular_z, min(max_angular_z, raw_w))

    return (float(linear_x), float(angular_z))


class StepSearchController:
    """Anti-blur OBSERVE <-> 30-degree ROTATE controller (inspired by a2_mini dori_search_car)."""

    def __init__(
        self,
        step_angle_deg: float = 30.0,
        spin_speed_rad_s: float = 0.60,
        observe_sec: float = 0.80,
        max_steps: int = 12,
    ) -> None:
        self.step_angle_rad = math.radians(step_angle_deg)
        self.spin_speed = abs(float(spin_speed_rad_s))
        self.rotate_duration = self.step_angle_rad / max(0.1, self.spin_speed)
        self.observe_sec = float(observe_sec)
        self.max_steps = int(max_steps)
        self.reset()

    def reset(self) -> None:
        self.phase = 'OBSERVE'
        self.phase_elapsed = 0.0
        self.steps_done = 0

    def step(self, dt: float) -> Tuple[float, bool]:
        """Advance search controller by dt seconds.

        Returns:
            (angular_z_cmd, cycle_failed)
        """
        self.phase_elapsed += max(0.0, float(dt))

        if self.phase == 'OBSERVE':
            if self.phase_elapsed >= self.observe_sec:
                if self.steps_done >= self.max_steps:
                    self.reset()
                    return (0.0, True)
                self.phase = 'ROTATE'
                self.phase_elapsed = 0.0
            return (0.0, False)

        # ROTATE phase (clockwise = negative angular.z)
        if self.phase_elapsed >= self.rotate_duration:
            self.steps_done += 1
            self.phase = 'OBSERVE'
            self.phase_elapsed = 0.0
            return (0.0, False)

        return (-self.spin_speed, False)
