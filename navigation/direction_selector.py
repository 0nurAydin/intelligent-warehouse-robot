import math


class DirectionSelector:

    def __init__(self):

        # Decision weights
        self.goal_weight = 0.50
        self.clearance_weight = 0.30
        self.space_weight = 0.20



    def calculate_score(self, angle_error,
                        clearance, free_space):

        # Normalize goal alignment
        goal_score = 1 - abs(angle_error) / math.pi

        # Normalize clearance
        clearance_score = min(clearance / 2.0, 1.0)

        # Calculate weighted score
        score = (
            self.goal_weight * goal_score
            + self.clearance_weight * clearance_score
            + self.space_weight * free_space
        )

        return score

    def select_direction(self, left_score, right_score,
                         left_clear, right_clear):

        # İki yön de kapalı
        if not left_clear and not right_clear:
            return "STOP"

        # Sadece sağ açık
        if not left_clear:
            return "RIGHT"

        # Sadece sol açık
        if not right_clear:
            return "LEFT"

        # İki yön de açıksa puanları karşılaştır
        if left_score >= right_score:
            return "LEFT"

        return "RIGHT"