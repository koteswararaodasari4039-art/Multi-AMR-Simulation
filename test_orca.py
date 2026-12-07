
from algorithms.orca import ORCA

orca = ORCA(
    time_horizon=3.0,
    radius=0.5,
    max_speed=1.5
)

# Robot 1 is moving right.
robot1_position = (0, 0)
robot1_preferred_velocity = (1, 0)

# Robot 2 is moving left.
robot2 = {
    "position": (2, 0),
    "velocity": (-1, 0),
    "radius": 0.5
}

new_velocity = orca.calculate_velocity(
    robot1_position,
    robot1_preferred_velocity,
    [robot2]
)

print("Original velocity:", robot1_preferred_velocity)
print("ORCA adjusted velocity:", new_velocity)
