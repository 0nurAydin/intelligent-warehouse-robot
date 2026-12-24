import sys
from pathlib import Path
import math

from controller import Robot

# Ana proje klasörüne eriş
sys.path.insert(0, str(Path(__file__).resolve().parents[3]))

from navigation.obstacle_detection import ObstacleDetector
from navigation.direction_selector import DirectionSelector
from sensors.lidar import LidarProcessor
from amr_r60 import rotation_safe
from config import robot_config as cfg


# Robot oluştur
robot = Robot()
timestep = int(robot.getBasicTimeStep())
dt = timestep / 1000

# LiDAR
lidar = robot.getDevice("lidar")
lidar.enable(13 * timestep)

# Motorlar
left_motor = robot.getDevice("left_motor")
right_motor = robot.getDevice("right_motor")

# Hız kontrol moduna geç
left_motor.setPosition(float("inf"))
right_motor.setPosition(float("inf"))

left_motor.setVelocity(0)
right_motor.setVelocity(0)

# Engel algılama ve karar verme
detector = ObstacleDetector()
lidar_processor = LidarProcessor()
selector = DirectionSelector()

# Robot parametreleri
wheel_radius = cfg.WHEEL_RADIUS
max_speed = cfg.MAX_SPEED
acceleration = cfg.ACCELERATION
deceleration = cfg.DECELERATION

speed = 0
braking = False
step_count = 0

# Kontrol döngüsü
while robot.step(timestep) != -1:

    step_count += 1

    # İlk LiDAR ölçümünü bekle
    if step_count < 13:
        continue

    distances = lidar.getRangeImage()

    # Engel kontrolü
    if distances is None:
        braking = True

    elif detector.detect(distances):
        braking = True

    # Hızlanma ve frenleme
    if braking:
        speed = max(0, speed - deceleration * dt)

    else:
        speed = min(max_speed, speed + acceleration * dt)

    # Doğrusal hızı açısal hıza dönüştür
    wheel_speed = speed / wheel_radius

    # Motorlara gönder
    left_motor.setVelocity(wheel_speed)
    right_motor.setVelocity(wheel_speed)

    # Telemetry
    if step_count % 125 == 0 and distances is not None:

        left, front, right = lidar_processor.process(distances)

        print("--------------------------")

        print(f"Speed: {speed:.2f} m/s")

        print(
            f"LEFT  | Clearance: {left[0]:.2f} m "
            f"| Free: {left[1]*100:.1f}%"
        )

        print(
            f"FRONT | Clearance: {front[0]:.2f} m "
            f"| Free: {front[1]*100:.1f}%"
        )

        print(
            f"RIGHT | Clearance: {right[0]:.2f} m "
            f"| Free: {right[1]*100:.1f}%"
        )

        left_clear = detector.is_path_clear(distances, 90)

        front_clear = detector.is_path_clear(distances, 0)

        right_clear = detector.is_path_clear(distances, -90)

        print("Left Clear:", left_clear)
        print("Front Clear:", front_clear)
        print("Right Clear:", right_clear)
        can_rotate = rotation_safe(distances)
        print("Rotation Safe:", can_rotate)

        if braking and speed == 0:

            # Test için hedef robotun tam karşısında
            goal_angle = 0

            # Hedef yönünden sapmalar
            left_error = math.pi / 2 - goal_angle
            right_error = -math.pi / 2 - goal_angle

            # Sol tarafın puanı
            left_score = selector.calculate_score(
                left_error,
                left[0],
                left[1]
            )

            # Sağ tarafın puanı
            right_score = selector.calculate_score(
                right_error,
                right[0],
                right[1]
            )

            # Karar ver
            direction = selector.select_direction(
                left_score,
                right_score,
                left_clear,
                right_clear
            )

            print("Left Score:", round(left_score, 3))
            print("Right Score:", round(right_score, 3))
            print("Decision:", direction)