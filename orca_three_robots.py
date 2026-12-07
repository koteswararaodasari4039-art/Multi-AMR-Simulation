
import pygame
import math

from algorithms.orca import ORCA

pygame.init()

WIDTH = 900
HEIGHT = 700

screen = pygame.display.set_mode((WIDTH, HEIGHT))
pygame.display.set_caption("Three AMRs - Collision Avoidance")

clock = pygame.time.Clock()

font = pygame.font.SysFont("Arial", 20)
small_font = pygame.font.SysFont("Arial", 16)

WHITE = (245, 245, 245)
BLACK = (20, 20, 20)
BLUE = (40, 110, 255)
RED = (230, 60, 60)
GREEN = (30, 180, 80)
YELLOW = (255, 190, 30)
GRAY = (170, 170, 170)

ROBOT_RADIUS = 22
TIME_STEP = 0.05
PREFERRED_SPEED = 100

orca = ORCA(
    time_horizon=3.0,
    radius=ROBOT_RADIUS,
    max_speed=PREFERRED_SPEED,
    time_step=TIME_STEP
)

robots = [
    {
        "name": "AMR 1",
        "position": [120.0, 350.0],
        "velocity": [0.0, 0.0],
        "goal": [780.0, 350.0],
        "color": BLUE
    },
    {
        "name": "AMR 2",
        "position": [450.0, 100.0],
        "velocity": [0.0, 0.0],
        "goal": [450.0, 600.0],
        "color": RED
    },
    {
        "name": "AMR 3",
        "position": [780.0, 350.0],
        "velocity": [0.0, 0.0],
        "goal": [120.0, 350.0],
        "color": GREEN
    }
]


def normalize(dx, dy):

    distance = math.hypot(dx, dy)

    if distance == 0:
        return 0, 0

    return dx / distance, dy / distance


def preferred_velocity(robot):

    dx = robot["goal"][0] - robot["position"][0]
    dy = robot["goal"][1] - robot["position"][1]

    nx, ny = normalize(dx, dy)

    return (
        nx * PREFERRED_SPEED,
        ny * PREFERRED_SPEED
    )


def calculate_all_velocities():

    velocities = []

    # Calculate each robot's velocity using
    # the same snapshot of all robot positions.
    for i, robot in enumerate(robots):

        neighbors = []

        for j, other in enumerate(robots):

            if i == j:
                continue

            neighbors.append({
                "position": tuple(other["position"]),
                "velocity": tuple(other["velocity"]),
                "radius": ROBOT_RADIUS
            })

        preferred = preferred_velocity(robot)

        adjusted = orca.calculate_velocity(
            tuple(robot["position"]),
            preferred,
            neighbors,
            current_velocity = tuple(robot["velocity"])
        )

        velocities.append(adjusted)

    return velocities


def update_robots():

    velocities = calculate_all_velocities()

    # First assign every velocity.
    for i, robot in enumerate(robots):
        robot["velocity"] = list(velocities[i])

    # Then update all positions.
    for robot in robots:

        robot["position"][0] += (
            robot["velocity"][0] * TIME_STEP
        )

        robot["position"][1] += (
            robot["velocity"][1] * TIME_STEP
        )

        dx = robot["goal"][0] - robot["position"][0]
        dy = robot["goal"][1] - robot["position"][1]

        if math.hypot(dx, dy) < 8:

            robot["position"] = list(robot["goal"])
            robot["velocity"] = [0.0, 0.0]


def minimum_distance():

    minimum = float("inf")

    for i in range(len(robots)):

        for j in range(i + 1, len(robots)):

            dx = robots[i]["position"][0] - robots[j]["position"][0]
            dy = robots[i]["position"][1] - robots[j]["position"][1]

            distance = math.hypot(dx, dy)

            minimum = min(minimum, distance)

    return minimum


def draw_arrow(start, velocity, color):

    end = (
        int(start[0] + velocity[0] * 0.8),
        int(start[1] + velocity[1] * 0.8)
    )

    pygame.draw.line(
        screen,
        color,
        start,
        end,
        3
    )


def draw_robots():

    for robot in robots:

        x, y = robot["position"]

        pygame.draw.circle(
            screen,
            robot["color"],
            (int(x), int(y)),
            ROBOT_RADIUS
        )

        label = small_font.render(
            robot["name"],
            True,
            WHITE
        )

        screen.blit(
            label,
            (int(x) - 28, int(y) - 8)
        )

        # Goal marker.
        gx, gy = robot["goal"]

        pygame.draw.circle(
            screen,
            robot["color"],
            (int(gx), int(gy)),
            10,
            3
        )

        # Velocity arrow.
        draw_arrow(
            (int(x), int(y)),
            robot["velocity"],
            YELLOW
        )


def draw_information():

    distance = minimum_distance()

    screen.blit(
        font.render(
            "Three AMR Collision Avoidance",
            True,
            BLACK
        ),
        (20, 20)
    )

    screen.blit(
        small_font.render(
            f"Minimum robot distance: {distance:.1f} pixels",
            True,
            BLACK
        ),
        (20, 55)
    )

    safe_distance = ROBOT_RADIUS * 2

    if distance < safe_distance:

        status = "WARNING: SAFETY DISTANCE VIOLATED"
        color = RED

    else:

        status = "Safety distance maintained"
        color = GREEN

    screen.blit(
        font.render(
            status,
            True,
            color
        ),
        (20, 85)
    )


running = True

while running:

    for event in pygame.event.get():

        if event.type == pygame.QUIT:
            running = False

        if event.type == pygame.KEYDOWN:

            if event.key == pygame.K_ESCAPE:
                running = False

    update_robots()

    screen.fill(WHITE)

    # Draw intersection.
    pygame.draw.line(
        screen,
        GRAY,
        (450, 0),
        (450, HEIGHT),
        1
    )

    pygame.draw.line(
        screen,
        GRAY,
        (0, 350),
        (WIDTH, 350),
        1
    )

    draw_robots()
    draw_information()

    pygame.display.flip()

    clock.tick(60)

pygame.quit()
