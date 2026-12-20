import math
import matplotlib.pyplot as plt
import random

from sensors.encoder import Encoder
from sensors.imu import Gyroscope
from localization.odometry import Odometry
from localization.sensor_fusion import SensorFusion


# Physical robot parameters
left_radius = 0.049
right_radius = 0.05
wheel_distance = 0.30

# Create sensors
left_encoder = Encoder(1000)
right_encoder = Encoder(1000)

random.seed(42)

gyro = Gyroscope(bias=0.01, noise_std=0.005)

estimated_bias = gyro.calibrate()

print("Estimated Bias:", estimated_bias)

# Create estimation algorithms
odometry = Odometry(0.05, 0.30, 1000)
fusion = SensorFusion(0.05, 1000)
calibrated_fusion = SensorFusion(0.05, 1000)

# Initial position
x = 0
y = 0
theta = 0

dt = 0.01

# Data storage
real_x = [0]
real_y = [0]

odo_x = [0]
odo_y = [0]

fusion_x = [0]
fusion_y = [0]

calibrated_x = [0]
calibrated_y = [0]

# Simulation loop
for i in range(1000):

    left_rpm = 100
    right_rpm = 100

    # Real wheel velocities
    v_left = 2 * math.pi * left_radius * left_rpm / 60
    v_right = 2 * math.pi * right_radius * right_rpm / 60

    v = (v_right + v_left) / 2
    omega = (v_right - v_left) / wheel_distance

    # Ground truth
    x += v * math.cos(theta) * dt
    y += v * math.sin(theta) * dt
    theta += omega * dt

    # Sensor measurements
    left_counts = left_encoder.measure(left_rpm, dt)
    right_counts = right_encoder.measure(right_rpm, dt)

    gyro_omega = gyro.measure(omega)
    corrected_omega = gyro.correct(gyro_omega)

    # Encoder-based odometry
    x_odo, y_odo, theta_odo = odometry.update(
        left_counts, right_counts
    )

    # Sensor fusion
    x_f, y_f, theta_f = fusion.update(
        left_counts, right_counts, gyro_omega, dt
    )

    x_cal, y_cal, theta_cal = calibrated_fusion.update(
        left_counts, right_counts, corrected_omega, dt
    )

    calibrated_x.append(x_cal)
    calibrated_y.append(y_cal)

    # Store data
    real_x.append(x)
    real_y.append(y)

    odo_x.append(x_odo)
    odo_y.append(y_odo)

    fusion_x.append(x_f)
    fusion_y.append(y_f)


# Calculate position errors
odometry_error = math.hypot(x - x_odo, y - y_odo)

fusion_error = math.hypot(x - x_f, y - y_f)

calibrated_error = math.hypot(x - x_cal, y - y_cal)

print("Calibrated Error:",
      round(calibrated_error, 4), "m")

improvement = (
    (odometry_error - fusion_error)
    / odometry_error * 100
)

print("Odometry Error:", round(odometry_error, 4), "m")
print("Fusion Error:", round(fusion_error, 4), "m")
print("Improvement:", round(improvement, 2), "%")


# Visualization
plt.figure(figsize=(12, 6))

plt.plot(real_x, real_y,
         label="Ground Truth", linewidth=3)

plt.plot(odo_x, odo_y,
         "--", label="Encoder Odometry", linewidth=2)

plt.plot(fusion_x, fusion_y,
         "g--", label="Sensor Fusion", linewidth=2)

plt.xlabel("X Position (m)")
plt.ylabel("Y Position (m)")
plt.title("Localization - Sensor Fusion Comparison")

plt.axis("equal")
plt.grid()
plt.plot(calibrated_x, calibrated_y,
         "r--", label="Calibrated Fusion",
         linewidth=2)
plt.legend()
plt.show()