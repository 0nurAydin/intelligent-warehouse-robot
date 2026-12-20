import math
import random
import matplotlib.pyplot as plt

from controllers.pid import PIDController
from controllers.go_to_goal import GoToGoalController
from models.motor import Motor
from models.robot import Robot
from sensors.encoder import Encoder
from sensors.imu import Gyroscope
from localization.sensor_fusion import SensorFusion


# Create robot
robot = Robot(0.05, 0.30)

# Create motors
left_motor = Motor()
right_motor = Motor()

# Create PID controllers
left_pid = PIDController(5, 10, 0.5)
right_pid = PIDController(5, 10, 0.5)

# Navigation controller
navigation = GoToGoalController()

# Create sensors
left_encoder = Encoder(1000)
right_encoder = Encoder(1000)

random.seed(42)

gyro = Gyroscope(bias=0.01, noise_std=0.005)
gyro.calibrate()

# Localization
fusion = SensorFusion(0.05, 1000)

# Waypoint coordinates
waypoints = [
    (2, 0),
    (2, 2),
    (4, 2)
]

current_index = 0

dt = 0.01
stopping = False
reached = False

# Data storage
real_x = [0]
real_y = [0]

estimated_x = [0]
estimated_y = [0]


# Simulation loop
for i in range(6000):

    # Select current waypoint
    target_x, target_y = waypoints[current_index]

    # 1. Calculate navigation commands
    v, omega = navigation.compute(
        fusion.x,
        fusion.y,
        fusion.theta,
        target_x,
        target_y
    )

    # 2. Stop when target is reached
    if v == 0 and omega == 0:
        stopping = True

    if stopping:
        v = 0
        omega = 0

    # 3. Inverse kinematics
    left_target, right_target = robot.inverse_kinematics(
        v, omega
    )

    # 4. PID motor control
    left_control = left_pid.update(
        left_target, left_motor.speed, dt
    )

    right_control = right_pid.update(
        right_target, right_motor.speed, dt
    )

    # 5. Actual angular velocity
    _, real_omega = robot.calculate_velocity(
        left_motor.speed, right_motor.speed
    )

    # 6. Sensor measurements
    left_counts = left_encoder.measure(
        left_motor.speed, dt
    )

    right_counts = right_encoder.measure(
        right_motor.speed, dt
    )

    gyro_omega = gyro.measure(real_omega)
    corrected_omega = gyro.correct(gyro_omega)

    # 7. Update estimated position
    fusion.update(
        left_counts,
        right_counts,
        corrected_omega,
        dt
    )

    # 8. Update actual position
    robot.update_position(
        left_motor.speed,
        right_motor.speed,
        dt
    )

    # 9. Update motor dynamics
    left_motor.update(left_control, 0, dt)
    right_motor.update(right_control, 0, dt)

    # 10. Store positions
    real_x.append(robot.x)
    real_y.append(robot.y)

    estimated_x.append(fusion.x)
    estimated_y.append(fusion.y)

     # Check if motors have stopped
    if stopping and max(
        abs(left_motor.speed),
        abs(right_motor.speed)
    ) < 0.1:

        error = math.hypot(
            target_x - robot.x,
            target_y - robot.y
        )

        print("Waypoint:", current_index + 1)
        print("Position error:", round(error * 100, 2), "cm")

        # Select next waypoint
        current_index += 1

        # Check if all waypoints are completed
        if current_index >= len(waypoints):
            reached = True
            break

        # Continue movement
        stopping = False


# Performance analysis
final_error = math.hypot(
    target_x - robot.x,
    target_y - robot.y
)

print("Target reached:", reached)
print("Simulation time:", round((i + 1) * dt, 2), "s")
print("Final X:", round(robot.x, 3), "m")
print("Final Y:", round(robot.y, 3), "m")
print("Position error:", round(final_error * 100, 2), "cm")


# Visualization
plt.figure(figsize=(10, 7))

plt.plot(real_x, real_y,
         label="Actual Trajectory",
         linewidth=2)

plt.plot(estimated_x, estimated_y,
         "--", label="Estimated Trajectory")

plt.scatter(0, 0, color="green",
            s=120, label="Start")

# Draw waypoints
for index, (wx, wy) in enumerate(waypoints):

    plt.scatter(wx, wy,
                color="red",
                marker="*",
                s=250)

    plt.text(wx + 0.08, wy + 0.08,
             f"WP {index + 1}")

plt.scatter(robot.x, robot.y,
            color="blue",
            s=60,
            label="Final Position")

plt.xlabel("X Position (m)")
plt.ylabel("Y Position (m)")
plt.title("Autonomous Warehouse Robot - Waypoint Tracking")

plt.axis("equal")
plt.grid()
plt.legend()
plt.show()