import math

class Odometry:

    def __init__(self, wheel_radius, wheel_distance, cpr):

        self.r = wheel_radius
        self.L = wheel_distance
        self.cpr = cpr

        self.x = 0
        self.y = 0
        self.theta = 0

    def update(self, left_counts, right_counts):

        # Wheel displacements
        distance_left = (
            left_counts / self.cpr * 2 * math.pi * self.r
        )

        distance_right = (
            right_counts / self.cpr * 2 * math.pi * self.r
        )

        # Robot displacement
        distance = (distance_right + distance_left) / 2

        # Angular displacement
        delta_theta = (
            distance_right - distance_left
        ) / self.L

        # Position estimation
        self.x += distance * math.cos(self.theta)
        self.y += distance * math.sin(self.theta)

        self.theta += delta_theta

        return self.x, self.y, self.theta