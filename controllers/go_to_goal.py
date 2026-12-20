import math


class GoToGoalController:

    def __init__(self):

        # Controller gains
        self.kv = 0.8
        self.kw = 2.0

        # Velocity limits
        self.max_v = 0.5
        self.max_w = 1.5

        # Target tolerance
        self.tolerance = 0.05

    def compute(self, x, y, theta, target_x, target_y):

        # Position errors
        dx = target_x - x
        dy = target_y - y

        # Distance to target
        distance = math.hypot(dx, dy)

        # Desired heading
        target_angle = math.atan2(dy, dx)

        # Heading error
        angle_error = target_angle - theta

        # Normalize angle
        angle_error = math.atan2(
            math.sin(angle_error),
            math.cos(angle_error)
        )

        # Stop near the target
        if distance <= self.tolerance:
            return 0, 0

        # Linear velocity controller
        v = min(self.max_v, self.kv * distance)

        # Reduce speed when misaligned
        v *= max(0, math.cos(angle_error))

        # Angular velocity controller
        omega = self.kw * angle_error

        # Limit angular velocity
        omega = max(-self.max_w,
                    min(self.max_w, omega))

        return v, omega