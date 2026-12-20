from controllers.pid import PIDController
from models.motor import Motor
from models.robot import Robot
import matplotlib.pyplot as plt

# Create controllers
left_pid = PIDController(5, 10, 0.5)
right_pid = PIDController(5, 10, 0.5)

# Create motors
left_motor = Motor()
right_motor = Motor()

# Simulation parameters
target_speed = 100
dt = 0.01

time = []
left_speeds = []
right_speeds = []

# Simulation loop
for i in range(1200):

    t = i * dt

    # Load disturbance
    if 5 <= t < 8:
        left_load = 50
    else:
        left_load = 0

    right_load = 0

    # Calculate control signals
    left_control = left_pid.update(
        target_speed, left_motor.speed, dt
    )

    right_control = right_pid.update(
        target_speed, right_motor.speed, dt
    )

    # Store data
    time.append(t)
    left_speeds.append(left_motor.speed)
    right_speeds.append(right_motor.speed)

    # Update motors
    left_motor.update(left_control, left_load, dt)
    right_motor.update(right_control, right_load, dt)

# Visualization
plt.plot(time, left_speeds, label="Left Motor")
plt.plot(time, right_speeds, "--", label="Right Motor")

plt.axhline(100, color="red",
            linestyle=":", label="Target Speed")

plt.axvspan(5, 8, color="orange",
            alpha=0.2, label="Left Motor Load")

plt.xlabel("Time (s)")
plt.ylabel("Speed (rpm)")
plt.title("Independent Dual Motor PID Control")
plt.legend()
plt.grid()
plt.show()

robot = Robot(0.05, 0.30)

v, omega = robot.calculate_velocity(100, 100)

print("Linear velocity:", v, "m/s")
print("Angular velocity:", omega, "rad/s")