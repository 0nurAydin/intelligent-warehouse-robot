from sensors.encoder import Encoder
from localization.odometry import Odometry
import math

left_encoder = Encoder(1000)
right_encoder = Encoder(1000)

odometry = Odometry(0.05, 0.30, 1000)

dt = 0.01

for i in range(1000):

    left_counts = left_encoder.measure(100, dt)
    right_counts = right_encoder.measure(100, dt)

    x, y, theta = odometry.update(
        left_counts, right_counts
    )

print("Estimated X:", round(x, 4), "m")
print("Estimated Y:", round(y, 4), "m")
print("Heading:", round(math.degrees(theta), 2), "degrees")