import math

from navigation.direction_selector import DirectionSelector


selector = DirectionSelector()

left_score = selector.calculate_score(
    math.radians(60),
    2.0,
    0.8
)

right_score = selector.calculate_score(
    math.radians(15),
    1.5,
    0.6
)

direction = selector.select_direction(
    left_score,
    right_score,
    0.50,
    0.45
)

print("Left Score:", round(left_score, 3))
print("Right Score:", round(right_score, 3))
print("Selected Direction:", direction)