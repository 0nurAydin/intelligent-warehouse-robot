from sensors.encoder import Encoder
from localization.odometry import Odometry
import matplotlib.pyplot as plt
import math

# Physical robot parameters
left_radius = 0.049
right_radius = 0.05
wheel_distance = 0.30

# Sensors
left_encoder = Encoder(1000)
right_encoder = Encoder(1000)

# Estimated robot parameters
odometry = Odometry(0.05, 0.30, 1000)

# Initial position
x = 0
y = 0
theta = 0

dt = 0.01

# Data storage
real_x = [0]
real_y = [0]

estimated_x = [0]
estimated_y = [0]

# Simulation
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

    # Encoder measurements
    left_counts = left_encoder.measure(left_rpm, dt)
    right_counts = right_encoder.measure(right_rpm, dt)

    # Odometry estimation
    x_est, y_est, theta_est = odometry.update(
        left_counts, right_counts
    )

    # Store results
    real_x.append(x)
    real_y.append(y)

    estimated_x.append(x_est)
    estimated_y.append(y_est)

# Calculate position error
position_error = math.sqrt(
    (x - x_est)**2 + (y - y_est)**2
)

print("Real X:", round(x, 3), "m")
print("Real Y:", round(y, 3), "m")
print("Estimated X:", round(x_est, 3), "m")
print("Estimated Y:", round(y_est, 3), "m")
print("Position Error:", round(position_error, 3), "m")

# Visualization
plt.figure(figsize=(12, 5))

plt.plot(real_x, real_y,
         label="Ground Truth", linewidth=2)

plt.plot(estimated_x, estimated_y,
         "--", label="Odometry Estimation", linewidth=2)

plt.scatter(real_x[-1], real_y[-1],
            color="blue", s=80)

plt.scatter(estimated_x[-1], estimated_y[-1],
            color="orange", s=80)

plt.xlabel("X Position (m)")
plt.ylabel("Y Position (m)")
plt.title("Odometry Drift - Wheel Radius Mismatch")

plt.axis("equal")
plt.grid()
plt.legend()
plt.show()