from controllers.go_to_goal import GoToGoalController
import math

controller = GoToGoalController()

# Current robot position
x = 0
y = 0
theta = 0

# Target position
target_x = 4
target_y = 3

# Calculate velocity commands
v, omega = controller.compute(
    x, y, theta, target_x, target_y
)

print("Linear velocity:", round(v, 3), "m/s")
print("Angular velocity:", round(omega, 3), "rad/s")
print("Turning rate:", round(math.degrees(omega), 2), "deg/s")