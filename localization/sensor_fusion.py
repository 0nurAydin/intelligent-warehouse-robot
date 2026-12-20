import math


class SensorFusion:

    def __init__(self, wheel_radius, cpr):

        # Robot parameters
        self.r = wheel_radius
        self.cpr = cpr

        # Initial estimated position
        self.x = 0
        self.y = 0
        self.theta = 0

    def update(self, left_counts, right_counts,
               gyro_omega, dt):

        # Calculate wheel displacements
        distance_left = (
            left_counts / self.cpr * 2 * math.pi * self.r
        )

        distance_right = (
            right_counts / self.cpr * 2 * math.pi * self.r
        )

        # Calculate average displacement
        distance = (distance_left + distance_right) / 2

        # Calculate angular displacement
        delta_theta = gyro_omega * dt

        # Update estimated position
        self.x += distance * math.cos(self.theta)
        self.y += distance * math.sin(self.theta)

        # Update estimated heading
        self.theta += delta_theta

        return self.x, self.y, self.theta