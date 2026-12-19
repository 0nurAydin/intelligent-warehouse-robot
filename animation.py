import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from robot import Robot
import math

robot = Robot(0.05, 0.30)

dt = 0.01

x_positions = [0]
y_positions = [0]
angles = [0]

# Calculate trajectory
for i in range(1000):

    x, y, theta = robot.update_position(
        50, 100, dt
    )

    x_positions.append(x)
    y_positions.append(y)
    angles.append(theta)

# Create simulation environment
fig, ax = plt.subplots(figsize=(8, 8))

ax.set_xlim(-1, 1)
ax.set_ylim(-0.5, 1.5)

ax.set_aspect("equal")
ax.grid(True)

ax.set_xlabel("X Position (m)")
ax.set_ylabel("Y Position (m)")
ax.set_title("Warehouse Robot - Live Simulation")

# Create graphical objects
trajectory, = ax.plot([], [], "b-", linewidth=1)

robot_body, = ax.plot([], [], "ro", markersize=15)

direction, = ax.plot([], [], "k-", linewidth=3)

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
        [x, x + 0.15 * math.cos(theta)],
        [y, y + 0.15 * math.sin(theta)]
    )

    return trajectory, robot_body, direction

# Run animation
ani = FuncAnimation(
    fig,
    animate,
    frames=range(0, 1001, 5),
    interval=50,
    repeat=True,
    blit=True
)

plt.show()