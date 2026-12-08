"""Distance and heading control with optional speed feedback."""
from dataclasses import dataclass
from math import atan2, hypot, isfinite

from .policy import Command

OUTER_PI_KP_PARAMETERS = ('distance_kp', 'heading_kp')
PD_PARAMETERS = ('pd_distance_kp', 'pd_distance_kd', 'pd_heading_kp', 'pd_heading_kd')
SPEED_PD_PARAMETERS = ('linear_speed_kp', 'linear_speed_kd', 'angular_speed_kp', 'angular_speed_kd')
KI_PARAMETERS = ('distance_ki', 'heading_ki', 'linear_speed_ki', 'angular_speed_ki')


@dataclass(frozen=True)
class PIConfig:
    controller_mode: str = 'proportional'
    distance_kp: float = 0.6
    distance_ki: float = 0.12
    heading_kp: float = 2.0
    heading_ki: float = 0.02
    pd_distance_kp: float = 0.26
    pd_distance_kd: float = 0.0
    pd_heading_kp: float = 0.65
    pd_heading_kd: float = 0.22
    linear_speed_kp: float = 0.5
    linear_speed_ki: float = 3.0
    linear_speed_kd: float = 0.0
    angular_speed_kp: float = 0.4
    angular_speed_ki: float = 4.0
    angular_speed_kd: float = 0.0
    speed_feedback_timeout: float = 0.2

    def __post_init__(self):
        if self.controller_mode not in ('proportional', 'outer_pi', 'cascade_pi', 'cascade_pd', 'cascade_pid'):
            raise ValueError('invalid controller_mode')
        for name, value in vars(self).items():
            if name == 'controller_mode':
                continue
            if isinstance(value, bool) or not isfinite(value) or value < 0:
                raise ValueError(f'{name} must be finite and nonnegative')
        if self.speed_feedback_timeout == 0:
            raise ValueError('speed_feedback_timeout must be positive')


class PI:
    def __init__(self, kp, ki):
        self.kp = kp
        self.ki = ki
        self.integral = 0.0

    def reset(self):
        self.integral = 0.0

    def step(self, error, dt, lower, upper, derivative=0.0):
        proportional = self.kp * error + derivative
        output = proportional + self.integral
        increment = self.ki * error * dt
        # Allow the integral to unwind, while preventing growth into saturation.
        if increment > 0.0:
            self.integral += min(increment, max(0.0, upper - output))
        else:
            self.integral += max(increment, min(0.0, lower - output))
        return max(lower, min(upper, proportional + self.integral))


class FollowPI:
    def __init__(self, limits, config):
        self.limits = limits
        self.pid = config.controller_mode == 'cascade_pid'
        self.pd = self.pid or config.controller_mode == 'cascade_pd'
        self.cascade = self.pd or config.controller_mode == 'cascade_pi'
        self.config = config
        self.distance = PI(config.pd_distance_kp if self.pd else config.distance_kp,
                           0.0 if self.pd and not self.pid else config.distance_ki)
        self.heading = PI(config.pd_heading_kp if self.pd else config.heading_kp,
                          0.0 if self.pd and not self.pid else config.heading_ki)
        self.linear_speed = PI(config.linear_speed_kp, config.linear_speed_ki)
        self.angular_speed = PI(config.angular_speed_kp, config.angular_speed_ki)
        self.distance_pd_active = self.heading_pd_active = False
        self.derivative = self.speed_derivative = Command()

    def reset(self):
        self.distance.reset()
        self.heading.reset()
        self.linear_speed.reset()
        self.angular_speed.reset()
        self.distance_pd_active = self.heading_pd_active = False
        self.derivative = self.speed_derivative = Command()

    def step(self, forward, left, reason, linear_dt, angular_dt, feedback=None, *,
             rates=None, acceleration=None):
        """Return the Bunker command, outer-loop reference and tracking status."""
        if reason not in ('following', 'aligning'):
            self.reset()
            return Command(), Command(), reason
        if self.cascade and (feedback is None or not all(isfinite(v) for v in (
                feedback.linear, feedback.angular))):
            self.reset()
            return Command(), Command(), 'waiting_for_speed_feedback'

        limits = self.limits
        distance_d = heading_d = 0.0
        if reason == 'aligning':
            self.distance.reset()
            self.linear_speed.reset()
            self.distance_pd_active = False
            linear = 0.0
        else:
            error = hypot(forward, left) - limits.desired_distance - limits.distance_deadband
            if self.pd:
                if rates is not None and self.distance_pd_active:
                    distance_d = max(-0.06, min(0.06, self.config.pd_distance_kd * rates.linear))
                self.distance_pd_active = rates is not None
            linear = self.distance.step(error, linear_dt, 0.0, limits.max_linear, distance_d)

        angle = atan2(left, forward)
        if abs(angle) <= limits.heading_deadband:
            self.heading.reset()
            self.angular_speed.reset()
            self.heading_pd_active = False
            angular = 0.0
        else:
            if angle * self.heading.integral < 0.0:
                self.heading.reset()
                self.angular_speed.reset()
            if self.pd:
                if rates is not None and self.heading_pd_active:
                    heading_d = max(-0.12, min(0.12, self.config.pd_heading_kd * rates.angular))
                self.heading_pd_active = rates is not None
            angular = self.heading.step(angle, angular_dt, -limits.max_angular, limits.max_angular,
                                        heading_d)

        self.derivative = Command(distance_d, heading_d)
        reference = Command(linear, angular)
        if not self.cascade:
            return reference, reference, reason

        linear_d = angular_d = 0.0
        if self.pid and acceleration is not None:
            # Differentiate measured speed so a reference step does not cause a kick.
            if linear != 0.0:
                linear_d = max(-0.06, min(0.06, -self.config.linear_speed_kd * acceleration.linear))
            if angular != 0.0:
                angular_d = max(-0.12, min(0.12, -self.config.angular_speed_kd * acceleration.angular))
        self.speed_derivative = Command(linear_d, angular_d)
        if linear != 0.0:
            linear = self.linear_speed.step(
                linear - feedback.linear, linear_dt, 0.0, limits.max_linear, linear_d)
        else:
            self.linear_speed.reset()
        if angular != 0.0:
            angular = self.angular_speed.step(
                angular - feedback.angular, angular_dt, -limits.max_angular, limits.max_angular, angular_d)
        elif self.pid:
            self.angular_speed.reset()
        return Command(linear, angular), reference, reason
