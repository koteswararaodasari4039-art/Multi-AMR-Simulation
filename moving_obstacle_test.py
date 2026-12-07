
import pygame
import math

from algorithms.orca import ORCA

pygame.init()

# ---------------- CONFIGURATION ----------------

WIDTH = 900
HEIGHT = 600
FPS = 60

screen = pygame.display.set_mode((WIDTH, HEIGHT))
pygame.display.set_caption("AMR Moving Obstacle Avoidance")

clock = pygame.time.Clock()
font = pygame.font.SysFont(None, 26)

WHITE = (245, 245, 245)
BLUE = (40, 110, 255)
RED = (230, 60, 60)
BLACK = (20, 20, 20)
GREEN = (30, 180, 80)
GRAY = (170, 170, 170)

AMR_RADIUS = 15
OBSTACLE_RADIUS = 20

MAX_SPEED = 100
GOAL = (780, 300)

# ---------------- ORCA ----------------

orca = ORCA(
    time_horizon=3.0,
    radius=AMR_RADIUS,
    max_speed=MAX_SPEED,
    time_step=1 / FPS
)

# ---------------- ROBOT ----------------

robot_position = [100.0, 300.0]
robot_velocity = [0.0, 0.0]

# ---------------- MOVING OBSTACLE ----------------

obstacle_position = [450.0, 180.0]
obstacle_velocity = [0.0, 65.0]

obstacle_min_y = 150
obstacle_max_y = 450

# ---------------- HELPER FUNCTIONS ----------------

def distance(a, b):
    return math.hypot(
        a[0] - b[0],
        a[1] - b[1]
    )


def draw_text(text, x, y, color=BLACK):
    image = font.render(text, True, color)
    screen.blit(image, (x, y))


def move_obstacle(dt):

    obstacle_position[0] += obstacle_velocity[0] * dt
    obstacle_position[1] += obstacle_velocity[1] * dt

    if obstacle_position[1] >= obstacle_max_y:
        obstacle_position[1] = obstacle_max_y
        obstacle_velocity[1] = -abs(obstacle_velocity[1])

    elif obstacle_position[1] <= obstacle_min_y:
        obstacle_position[1] = obstacle_min_y
        obstacle_velocity[1] = abs(obstacle_velocity[1])


def get_preferred_velocity():

    direction_x = GOAL[0] - robot_position[0]
    direction_y = GOAL[1] - robot_position[1]

    distance_to_goal = math.hypot(
        direction_x,
        direction_y
    )

    if distance_to_goal < 5:
        return (0.0, 0.0)

    direction_x /= distance_to_goal
    direction_y /= distance_to_goal

    return (
        direction_x * MAX_SPEED,
        direction_y * MAX_SPEED
    )


def safe_position(position):

    x, y = position

    return (
        AMR_RADIUS <= x <= WIDTH - AMR_RADIUS
        and AMR_RADIUS <= y <= HEIGHT - AMR_RADIUS
    )


# ---------------- MAIN LOOP ----------------

running = True
completed = False
collision_detected = False
minimum_distance = float("inf")
avoidance_count = 0
simulation_time = 0.0

while running:

    dt = min(clock.tick(FPS) / 1000.0, 0.05)

    for event in pygame.event.get():

        if event.type == pygame.QUIT:
            running = False

    if not completed and not collision_detected:
        simulation_time += dt
        # Move the forklift.
        move_obstacle(dt)

        # AMR preferred velocity towards goal.
        preferred_velocity = get_preferred_velocity()

        # Moving obstacle is non-cooperative.
        neighbors = [
            {
                "position": tuple(obstacle_position),
                "velocity": tuple(obstacle_velocity),
                "radius": OBSTACLE_RADIUS,
                "responsibility": 1.0
            }
        ]

        # Calculate ORCA velocity.
        adjusted_velocity = orca.calculate_velocity(
            tuple(robot_position),
            preferred_velocity,
            neighbors,
            current_velocity=tuple(robot_velocity)
        )
        # Count when ORCA significantly changes the preferred velocity.
        velocity_difference = math.hypot(
            adjusted_velocity[0] - preferred_velocity[0],
            adjusted_velocity[1] - preferred_velocity[1]
)

        if velocity_difference > 10:
            avoidance_count += 1
        # Proposed robot movement.
        proposed_position = (
            robot_position[0] + adjusted_velocity[0] * dt,
            robot_position[1] + adjusted_velocity[1] * dt
        )

        # Check the next position against the moving obstacle.
        next_obstacle_position = (
            obstacle_position[0] + obstacle_velocity[0] * dt,
            obstacle_position[1] + obstacle_velocity[1] * dt
        )

        separation = distance(
            proposed_position,
            next_obstacle_position
        )

        minimum_separation = AMR_RADIUS + OBSTACLE_RADIUS

        if separation < minimum_separation:

            # Safety layer: stop if the proposed movement
            # would overlap the moving obstacle.
            adjusted_velocity = (0.0, 0.0)

        # Update AMR position.
        next_position = (
            robot_position[0] + adjusted_velocity[0] * dt,
            robot_position[1] + adjusted_velocity[1] * dt
        )

        if safe_position(next_position):

            robot_position[0] = next_position[0]
            robot_position[1] = next_position[1]

            robot_velocity[0] = adjusted_velocity[0]
            robot_velocity[1] = adjusted_velocity[1]

        else:

            robot_velocity = [0.0, 0.0]

        # Check actual separation after movement.
        actual_separation = distance(
            robot_position,
            obstacle_position
        )
        minimum_distance = min(
    minimum_distance,
    actual_separation
)

        if actual_separation < minimum_separation:
            collision_detected = True

        # Goal check.
        if distance(robot_position, GOAL) < 8:
            completed = True
            robot_velocity = [0.0, 0.0]

    # ---------------- DRAWING ----------------

    screen.fill(WHITE)

    # Goal.
    pygame.draw.circle(
        screen,
        GREEN,
        GOAL,
        12
    )

    pygame.draw.circle(
        screen,
        BLACK,
        GOAL,
        12,
        2
    )

    # Moving obstacle.
    pygame.draw.circle(
        screen,
        RED,
        (int(obstacle_position[0]), int(obstacle_position[1])),
        OBSTACLE_RADIUS
    )

    # AMR.
    pygame.draw.circle(
        screen,
        BLUE,
        (int(robot_position[0]), int(robot_position[1])),
        AMR_RADIUS
    )

    # Status.
    draw_text("BLUE: AMR", 20, 20, BLUE)
    draw_text("RED: Moving forklift", 20, 50, RED)
    draw_text("GREEN: Goal", 20, 80, GREEN)
    draw_text(
    f"Time: {simulation_time:.1f}s",
    20, 120
)

    draw_text(
    f"Avoidance frames: {avoidance_count}",
    20, 150
)

    draw_text(
    f"Minimum distance: {minimum_distance:.1f}px",
    20, 180
)

    draw_text(
    f"Robot speed: {math.hypot(*robot_velocity):.1f}px/s",
    20, 210
)
    if collision_detected:
        draw_text("COLLISION DETECTED!", 330, 30, RED)

    elif completed:
        draw_text("AMR REACHED GOAL!", 330, 30, GREEN)

    else:
        draw_text("Moving obstacle avoidance active", 300, 30)

    pygame.display.flip()

pygame.quit()
