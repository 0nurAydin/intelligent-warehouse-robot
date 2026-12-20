import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from models.robot import Robot
from models.motor import Motor
from controllers.pid import PIDController
import math

# Create robot
robot = Robot(0.05, 0.30)

# Create motors
left_motor = Motor()
right_motor = Motor()

# Create PID controllers
left_pid = PIDController(5, 10, 0.5)
right_pid = PIDController(5, 10, 0.5)

# Simulation parameters
dt = 0.01
target_speed = 100
Ky = 80
Ktheta = 60

# Data storage
x_positions = [0]
y_positions = [0]
angles = [0]

# Simulation loop
for i in range(1200):

    t = i * dt

    # Load disturbance
    if 5 <= t < 8:
        left_load = 50
    else:
        left_load = 0

    right_load = 0

    # Path controller
    correction = Ky * robot.y + Ktheta * robot.theta

    left_target = target_speed + correction
    right_target = target_speed - correction


    # PID control
    left_control = left_pid.update(
        left_target, left_motor.speed, dt
    )

    right_control = right_pid.update(
        right_target, right_motor.speed, dt
    )

    # Update robot position
    x, y, theta = robot.update_position(
        left_motor.speed, right_motor.speed, dt
    )

    # Update motor speeds
    left_motor.update(left_control, left_load, dt)
    right_motor.update(right_control, right_load, dt)

    # Store data
    x_positions.append(x)
    y_positions.append(y)
    angles.append(theta)

# Create simulation environment
fig, ax = plt.subplots(figsize=(13, 6))

ax.set_xlim(-0.5, 7)
ax.set_ylim(-1.5, 1.5)
ax.set_aspect("equal")
ax.grid(True, alpha=0.3)

ax.set_xlabel("X Position (m)")
ax.set_ylabel("Y Position (m)")
ax.set_title("PID Controlled Warehouse Robot")

# Reference trajectory
ax.axhline(0, color="gray", linestyle="--",
           label="Reference Path")

# Graphical objects
trajectory, = ax.plot([], [], "b-", linewidth=2,
                      label="Actual Path")

robot_body, = ax.plot([], [], "ro", markersize=14)

direction, = ax.plot([], [], "k-", linewidth=3)

info = ax.text(0.03, 0.88, "",
               transform=ax.transAxes)

ax.legend(loc="lower right")

# Animation function
def animate(frame):

    x = x_positions[frame]
    y = y_positions[frame]
    theta = angles[frame]

    trajectory.set_data(
        x_positions[:frame + 1],
        y_positions[:frame + 1]
    )

    robot_body.set_data([x], [y])

    direction.set_data(
        [x, x + 0.25 * math.cos(theta)],
        [y, y + 0.25 * math.sin(theta)]
    )

    info.set_text(
        f"Time: {frame * dt:.2f} s\n"
        f"Deviation: {y * 100:.2f} cm"
    )

    return trajectory, robot_body, direction, info

ani = FuncAnimation(
    fig,
    animate,
    frames=range(0, 1201, 5),
    interval=50,
    repeat=True,
    blit=True
)

plt.show()