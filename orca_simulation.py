
import pygame
import math

from algorithms.orca import ORCA


pygame.init()

# Window
WIDTH = 900
HEIGHT = 600

screen = pygame.display.set_mode((WIDTH, HEIGHT))
pygame.display.set_caption("ORCA - Robot Collision Avoidance")

clock = pygame.time.Clock()

font = pygame.font.SysFont("Arial", 20)
small_font = pygame.font.SysFont("Arial", 16)

# Colors
WHITE = (245, 245, 245)
BLACK = (20, 20, 20)
BLUE = (40, 110, 255)
RED = (230, 60, 60)
GREEN = (30, 180, 80)
GRAY = (170, 170, 170)
YELLOW = (255, 190, 30)

# ORCA controller
orca = ORCA(
    time_horizon=3.0,
    radius=25,
    max_speed=100
)

# Robot configuration
robots = [
    {
        "name": "AMR 1",
        "position": [150.0, 300.0],
        "velocity": [0.0, 0.0],
        "goal": [750.0, 300.0],
        "color": BLUE
    },
    {
        "name": "AMR 2",
        "position": [750.0, 300.0],
        "velocity": [0.0, 0.0],
        "goal": [150.0, 300.0],
        "color": RED
    }
]

ROBOT_RADIUS = 25
PREFERRED_SPEED = 100
TIME_STEP = 0.05

def normalize(dx, dy):

    distance = math.sqrt(dx * dx + dy * dy)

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

    angle = math.atan2(
        end[1] - start[1],
        end[0] - start[0]
    )

    arrow_size = 10

    left = (
        end[0] - arrow_size * math.cos(angle - 0.5),
        end[1] - arrow_size * math.sin(angle - 0.5)
    )

    right = (
        end[0] - arrow_size * math.cos(angle + 0.5),
        end[1] - arrow_size * math.sin(angle + 0.5)
    )

    pygame.draw.polygon(
        screen,
        color,
        [end, left, right]
    )


def calculate_velocities():

    new_velocities = []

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
            neighbors
        )

        new_velocities.append(adjusted)

    return new_velocities


def update_robots():

    new_velocities = calculate_velocities()

    for i, robot in enumerate(robots):

        robot["velocity"] = list(new_velocities[i])

    # Update positions simultaneously.
    for robot in robots:

        robot["position"][0] += (
            robot["velocity"][0] * TIME_STEP
        )

        robot["position"][1] += (
            robot["velocity"][1] * TIME_STEP
        )

        # Stop when goal is reached.
        dx = robot["goal"][0] - robot["position"][0]
        dy = robot["goal"][1] - robot["position"][1]

        if math.sqrt(dx * dx + dy * dy) < 8:

            robot["position"] = list(robot["goal"])
            robot["velocity"] = [0.0, 0.0]


def draw_robots():

    for robot in robots:

        x, y = robot["position"]

        # Safety radius
        pygame.draw.circle(
            screen,
            (*robot["color"], 45),
            (int(x), int(y)),
            ROBOT_RADIUS + 15,
            2
        )

        # Robot body
        pygame.draw.circle(
            screen,
            robot["color"],
            (int(x), int(y)),
            ROBOT_RADIUS
        )

        # Robot label
        label = small_font.render(
            robot["name"],
            True,
            WHITE
        )

        screen.blit(
            label,
            (int(x) - 28, int(y) - 8)
        )

        # Goal
        pygame.draw.circle(
            screen,
            GREEN,
            (
                int(robot["goal"][0]),
                int(robot["goal"][1])
            ),
            9,
            3
        )

        # Velocity arrow
        draw_arrow(
            (int(x), int(y)),
            tuple(robot["velocity"]),
            YELLOW
        )


def draw_information():

    screen.blit(
        font.render(
            "ORCA - Local Collision Avoidance",
            True,
            BLACK
        ),
        (20, 20)
    )

    screen.blit(
        small_font.render(
            "Yellow: Actual velocity",
            True,
            BLACK
        ),
        (20, 55)
    )

    screen.blit(
        small_font.render(
            "Green circles: Goals",
            True,
            BLACK
        ),
        (20, 80)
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

    draw_robots()
    draw_information()

    pygame.display.flip()

    clock.tick(60)


pygame.quit()
