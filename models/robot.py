import math

class Robot:

    def __init__(self, wheel_radius, wheel_distance):

        self.r = wheel_radius
        self.L = wheel_distance

        self.x = 0
        self.y = 0
        self.theta = 0

    def calculate_velocity(self, left_rpm, right_rpm):

        v_left = 2 * math.pi * self.r * left_rpm / 60
        v_right = 2 * math.pi * self.r * right_rpm / 60

        v = (v_right + v_left) / 2

        omega = (v_right - v_left) / self.L

        return v, omega

    def update_position(self, left_rpm, right_rpm, dt):

        v, omega = self.calculate_velocity(
            left_rpm, right_rpm
        )

        self.x += v * math.cos(self.theta) * dt
        self.y += v * math.sin(self.theta) * dt
        self.theta += omega * dt

        return self.x, self.y, self.theta

    def inverse_kinematics(self, v, omega):

        # Calculate wheel linear velocities
        v_left = v - (omega * self.L / 2)
        v_right = v + (omega * self.L / 2)

        # Convert m/s to RPM
        left_rpm = (60 * v_left) / (2 * math.pi * self.r)

        right_rpm = (60 * v_right) / (2 * math.pi * self.r)

        return left_rpm, right_rpm