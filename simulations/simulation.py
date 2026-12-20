from models.robot import Robot
import matplotlib.pyplot as plt

robot = Robot(0.05, 0.30)

dt = 0.01

x_positions = [robot.x]
y_positions = [robot.y]

for i in range(1000):

    left_rpm = 50
    right_rpm = 100

    x, y, theta = robot.update_position(
        left_rpm, right_rpm, dt
    )

    x_positions.append(x)
    y_positions.append(y)

plt.figure(figsize=(7, 7))

plt.plot(x_positions, y_positions,
         label="Robot Trajectory")

plt.scatter(x_positions[0], y_positions[0],
            color="green", label="Start", s=100)

plt.scatter(x_positions[-1], y_positions[-1],
            color="red", label="End", s=100)

plt.xlabel("X Position (m)")
plt.ylabel("Y Position (m)")
plt.title("Differential Drive Robot - 2D Trajectory")

plt.axis("equal")
plt.grid()
plt.legend()
plt.show()