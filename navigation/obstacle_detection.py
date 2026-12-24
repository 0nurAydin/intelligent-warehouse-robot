import math
from config import robot_config as cfg


class ObstacleDetector:

    def __init__(self):

        self.stop_distance = cfg.STOP_DISTANCE
        self.robot_width = cfg.ROBOT_WIDTH
        self.safety_margin = cfg.SAFETY_MARGIN

    def detect(self, distances):

        half_width = self.robot_width / 2 + self.safety_margin

        for i, distance in enumerate(distances):

            # Geçersiz ölçümleri atla
            if not math.isfinite(distance):
                continue

            # Işının açısını hesapla
            angle = math.radians(180 - i)

            # Kartezyen koordinatlara dönüştür
            x = distance * math.cos(angle)
            y = distance * math.sin(angle)

            # Engel kontrolü
            if 0 < x <= self.stop_distance and abs(y) <= half_width:
                return True

        return False
    def is_path_clear(self, distances, direction):

        # Kontrol parametreleri
        lookahead = cfg.LOOKAHEAD
        lidar_offset = cfg.LIDAR_OFFSET
        half_length = cfg.HALF_LENGTH

        half_width = self.robot_width / 2 + self.safety_margin

        # Kontrol yönünü radyana çevir
        alpha = math.radians(direction)

        for i, distance in enumerate(distances):

            if not math.isfinite(distance):
                continue

            angle = math.radians(180 - i)

            # Robot merkezine göre koordinatlar
            x = distance * math.cos(angle) + lidar_offset
            y = distance * math.sin(angle)

            # Koordinat dönüşümü
            x_new = x * math.cos(alpha) + y * math.sin(alpha)

            y_new = -x * math.sin(alpha) + y * math.cos(alpha)

            # Koridor içerisinde engel kontrolü
            if 0 < x_new <= lookahead + half_length:

                if abs(y_new) <= half_width:
                    return False

        return True