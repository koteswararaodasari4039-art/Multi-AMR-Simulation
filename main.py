
import pygame
import sys
import math
import copy
import csv
import os
from datetime import datetime

from algorithms.cbs import cbs
from algorithms.orca import ORCA


# =========================================================
# INITIALIZATION
# =========================================================

pygame.init()

CELL_SIZE = 32
ROWS = 20
COLS = 20
PANEL_WIDTH = 280

GRID_WIDTH = COLS * CELL_SIZE
WIDTH = GRID_WIDTH + PANEL_WIDTH
HEIGHT = ROWS * CELL_SIZE

screen = pygame.display.set_mode((WIDTH, HEIGHT))
pygame.display.set_caption("Multi-AMR Warehouse Simulation - Performance Dashboard")

clock = pygame.time.Clock()

FONT = pygame.font.SysFont("Arial", 17)
SMALL_FONT = pygame.font.SysFont("Arial", 13)
TITLE_FONT = pygame.font.SysFont("Arial", 20, bold=True)

FPS = 60

WHITE = (245, 245, 245)
BLACK = (20, 20, 20)
GREY = (190, 190, 190)
DARK_GREY = (55, 55, 55)
BLUE = (40, 120, 255)
GREEN = (30, 190, 100)
ORANGE = (255, 150, 30)
YELLOW = (255, 210, 40)
RED = (230, 55, 55)
PANEL_COLOR = (32, 36, 45)
LIGHT_GREY = (210, 210, 210)

ROBOT_RADIUS = 10
FORKLIFT_RADIUS = 13

MAX_SPEED = 58
SAFE_DISTANCE = ROBOT_RADIUS * 2 + 5
FORKLIFT_SAFE_DISTANCE = ROBOT_RADIUS + FORKLIFT_RADIUS + 5

ORCA_TIME_HORIZON = 2.0
FORKLIFT_RELEVANCE_MARGIN = 22


# =========================================================
# WAREHOUSE GRID
# =========================================================

grid = [
    [0 for _ in range(COLS)]
    for _ in range(ROWS)
]

STATIC_OBSTACLES = [
    (4, 3), (4, 4), (4, 5), (4, 6),
    (8, 3), (8, 4), (8, 5), (8, 6),
    (12, 10), (12, 11), (12, 12),
    (15, 4), (15, 5), (15, 6),
    (6, 14), (7, 14), (8, 14),
    (16, 14), (17, 14), (18, 14)
]

for x, y in STATIC_OBSTACLES:
    grid[y][x] = 1


# =========================================================
# ROBOT CONFIGURATION
# =========================================================

ROBOT_CONFIG = [
    {
        "name": "AMR 1",
        "start": (1, 1),
        "goal": (18, 18),
        "color": BLUE
    },
    {
        "name": "AMR 2",
        "start": (18, 1),
        "goal": (1, 17),
        "color": GREEN
    },
    {
        "name": "AMR 3",
        "start": (1, 18),
        "goal": (18, 2),
        "color": ORANGE
    }
]


# =========================================================
# GLOBAL PERFORMANCE METRICS
# =========================================================

simulation_time = 0.0

total_collision_events = 0
collision_pairs_current = set()

successful_cbs_recoveries = 0

total_distance_travelled = 0.0

# Individual completion times are stored here.
# None means the AMR has not completed its task.
completion_times = {
    config["name"]: None
    for config in ROBOT_CONFIG
}


def average_completion_time():

    completed_times = [
        value
        for value in completion_times.values()
        if value is not None
    ]

    if not completed_times:
        return None

    return sum(completed_times) / len(completed_times)


def completion_percentage():

    completed = sum(
        1 for value in completion_times.values()
        if value is not None
    )

    return (completed / len(ROBOT_CONFIG)) * 100


# =========================================================
# COORDINATE CONVERSION
# =========================================================

def cell_to_pixel(cell):

    x, y = cell

    return (
        x * CELL_SIZE + CELL_SIZE / 2,
        y * CELL_SIZE + CELL_SIZE / 2
    )


def pixel_to_cell(position):

    x, y = position

    cell_x = int(x // CELL_SIZE)
    cell_y = int(y // CELL_SIZE)

    cell_x = max(0, min(COLS - 1, cell_x))
    cell_y = max(0, min(ROWS - 1, cell_y))

    return (cell_x, cell_y)


def distance(a, b):

    return math.hypot(
        b[0] - a[0],
        b[1] - a[1]
    )


def normalize(vector):

    magnitude = math.hypot(vector[0], vector[1])

    if magnitude < 1e-9:
        return (0.0, 0.0)

    return (
        vector[0] / magnitude,
        vector[1] / magnitude
    )


def multiply(vector, value):

    return (
        vector[0] * value,
        vector[1] * value
    )


# =========================================================
# COLLISION CHECKS
# =========================================================

def circle_rectangle_collision(cx, cy, radius, rect):

    closest_x = max(rect.left, min(cx, rect.right))
    closest_y = max(rect.top, min(cy, rect.bottom))

    dx = cx - closest_x
    dy = cy - closest_y

    return dx * dx + dy * dy < radius * radius


def is_position_free(position, radius=ROBOT_RADIUS):

    x, y = position

    if (
        x < radius
        or y < radius
        or x > GRID_WIDTH - radius
        or y > HEIGHT - radius
    ):
        return False

    for ox, oy in STATIC_OBSTACLES:

        rect = pygame.Rect(
            ox * CELL_SIZE,
            oy * CELL_SIZE,
            CELL_SIZE,
            CELL_SIZE
        )

        if circle_rectangle_collision(
            x, y, radius, rect
        ):
            return False

    return True


def segment_is_free(start, velocity, dt):

    end = (
        start[0] + velocity[0] * dt,
        start[1] + velocity[1] * dt
    )

    travel_distance = distance(start, end)

    samples = max(
        2,
        int(travel_distance / 3) + 1
    )

    for i in range(samples + 1):

        ratio = i / samples

        point = (
            start[0] + (end[0] - start[0]) * ratio,
            start[1] + (end[1] - start[1]) * ratio
        )

        if not is_position_free(point):
            return False

    return True


def closest_approach_distance(
    position_a,
    velocity_a,
    position_b,
    velocity_b,
    dt
):

    relative_position = (
        position_b[0] - position_a[0],
        position_b[1] - position_a[1]
    )

    relative_velocity = (
        velocity_b[0] - velocity_a[0],
        velocity_b[1] - velocity_a[1]
    )

    speed_squared = (
        relative_velocity[0] ** 2
        + relative_velocity[1] ** 2
    )

    if speed_squared < 1e-9:
        return distance(position_a, position_b)

    t = -(
        relative_position[0] * relative_velocity[0]
        + relative_position[1] * relative_velocity[1]
    ) / speed_squared

    t = max(0.0, min(dt, t))

    closest_a = (
        position_a[0] + velocity_a[0] * t,
        position_a[1] + velocity_a[1] * t
    )

    closest_b = (
        position_b[0] + velocity_b[0] * t,
        position_b[1] + velocity_b[1] * t
    )

    return distance(closest_a, closest_b)


def pair_would_collide(robot_a, robot_b, velocity_a, velocity_b, dt):

    minimum_distance = closest_approach_distance(
        robot_a["position"],
        velocity_a,
        robot_b["position"],
        velocity_b,
        dt
    )

    return minimum_distance < SAFE_DISTANCE


def forklift_would_collide(robot, velocity, dt):

    if not forklift["active"]:
        return False

    minimum_distance = closest_approach_distance(
        robot["position"],
        velocity,
        forklift["position"],
        forklift["velocity"],
        dt
    )

    return minimum_distance < FORKLIFT_SAFE_DISTANCE


# =========================================================
# ACTUAL COLLISION EVENT TRACKING
# =========================================================


def detect_actual_collisions():

    global total_collision_events
    global collision_pairs_current

    current_collisions = set()

    # 1. AMR-to-AMR collision detection
    # Include completed robots because they remain physically visible.

    for i in range(len(robots)):

        for j in range(i + 1, len(robots)):

            separation = distance(
                robots[i]["position"],
                robots[j]["position"]
            )

            if separation < ROBOT_RADIUS * 2:

                pair_id = (
                    robots[i]["name"]
                    + "-"
                    + robots[j]["name"]
                )

                current_collisions.add(pair_id)

    # 2. AMR-to-forklift collision detection

    if forklift["active"]:

        for robot in robots:

            separation = distance(
                robot["position"],
                forklift["position"]
            )

            if separation < ROBOT_RADIUS + FORKLIFT_RADIUS:

                current_collisions.add(
                    robot["name"] + "-Forklift"
                )

    # 3. AMR-to-static-obstacle collision detection

    for robot in robots:

        if not is_position_free(
            robot["position"],
            ROBOT_RADIUS
        ):

            current_collisions.add(
                robot["name"] + "-StaticObstacle"
            )

    # 4. Count only newly detected collision events

    new_collisions = (
        current_collisions - collision_pairs_current
    )

    total_collision_events += len(new_collisions)

    collision_pairs_current = current_collisions


# =========================================================
# CBS INITIAL PLANNING
# =========================================================

def get_robot_data():

    return [
        {
            "name": item["name"],
            "start": item["start"],
            "goal": item["goal"]
        }
        for item in ROBOT_CONFIG
    ]


def calculate_initial_paths():

    print("\nCalculating initial CBS paths...")

    paths = cbs(
        copy.deepcopy(grid),
        get_robot_data()
    )

    if not paths:

        print("ERROR: CBS could not find collision-free paths.")
        return None

    print("CBS paths calculated successfully.")

    return paths


initial_paths = calculate_initial_paths()

if initial_paths is None:

    pygame.quit()
    sys.exit()


# =========================================================
# ROBOT OBJECTS
# =========================================================

robots = []

for i, config in enumerate(ROBOT_CONFIG):

    start_position = cell_to_pixel(config["start"])

    robots.append({
        "name": config["name"],
        "start": config["start"],
        "goal": config["goal"],
        "color": config["color"],

        "position": start_position,
        "velocity": (0.0, 0.0),

        "path": list(initial_paths[i]),
        "waypoint_index": 1,

        "completed": False,
        "steps": 0,

        "distance_travelled": 0.0,
        "completion_time": None,

        "stuck_timer": 0.0,
        "last_position": start_position,

        "replans": 0
    })


# =========================================================
# ORCA CONFIGURATION
# =========================================================

orca = ORCA(
    time_horizon=ORCA_TIME_HORIZON,
    radius=ROBOT_RADIUS,
    max_speed=MAX_SPEED,
    time_step=1 / FPS
)


# =========================================================
# MOVING FORKLIFT
# =========================================================

def choose_forklift_crossing_point():

    path = robots[0]["path"]

    for index in range(4, len(path)):

        x, y = path[index]

        if 3 <= y <= 15:
            return cell_to_pixel((x, y))

    return cell_to_pixel(path[min(5, len(path) - 1)])


crossing_point = choose_forklift_crossing_point()

forklift = {
    "position": (
        crossing_point[0],
        -FORKLIFT_RADIUS - 2
    ),

    "velocity": (0.0, 0.0),

    "target_y": HEIGHT + FORKLIFT_RADIUS + 2,

    "speed": 150,

    "active": False,
    "passed": False,

    "timer": 0.0,

    "stopped_events": 0
}


def update_forklift(dt):

    forklift["timer"] += dt

    if forklift["timer"] < 1.5:

        forklift["velocity"] = (0.0, 0.0)
        return

    forklift["active"] = True

    x, y = forklift["position"]

    if y < forklift["target_y"]:

        forklift["velocity"] = (
            0.0,
            forklift["speed"]
        )

        new_y = min(
            forklift["target_y"],
            y + forklift["speed"] * dt
        )

        forklift["position"] = (x, new_y)

        if new_y >= forklift["target_y"]:

            forklift["velocity"] = (0.0, 0.0)
            forklift["active"] = False
            forklift["passed"] = True

            print("Forklift crossing completed.")

    else:

        forklift["velocity"] = (0.0, 0.0)
        forklift["active"] = False
        forklift["passed"] = True


# =========================================================
# DYNAMIC CBS REPLANNING
# =========================================================

last_global_replan = -10.0


def replan_from_current_positions():

    global last_global_replan
    global successful_cbs_recoveries

    print("\nDeadlock recovery: requesting new CBS paths...")

    robot_data = []

    for robot in robots:

        current_cell = pixel_to_cell(robot["position"])

        robot_data.append({
            "name": robot["name"],
            "start": current_cell,
            "goal": robot["goal"]
        })

    new_paths = cbs(
        copy.deepcopy(grid),
        robot_data
    )

    if not new_paths:

        print("CBS recovery did not find new paths.")

        last_global_replan = simulation_time
        return False

    for i, robot in enumerate(robots):

        if robot["completed"]:
            continue

        robot["path"] = list(new_paths[i])
        robot["waypoint_index"] = 1
        robot["replans"] += 1
        robot["stuck_timer"] = 0.0

    successful_cbs_recoveries += 1

    last_global_replan = simulation_time

    print("CBS recovery paths updated.")

    return True


def check_for_stuck_robots(dt):

    if forklift["active"]:

        for robot in robots:

            robot["stuck_timer"] = 0.0
            robot["last_position"] = robot["position"]

        return

    needs_replanning = False

    for robot in robots:

        if robot["completed"]:
            continue

        moved = distance(
            robot["position"],
            robot["last_position"]
        )

        if moved < 0.5:
            robot["stuck_timer"] += dt
        else:
            robot["stuck_timer"] = 0.0

        robot["last_position"] = robot["position"]

        if robot["stuck_timer"] >= 8.0:
            needs_replanning = True

    if (
        needs_replanning
        and simulation_time - last_global_replan >= 12.0
    ):

        replan_from_current_positions()


# =========================================================
# ROBOT COMPLETION TRACKING
# =========================================================

def mark_robot_completed(robot):

    if robot["completed"]:
        return

    robot["completed"] = True
    robot["velocity"] = (0.0, 0.0)

    robot["completion_time"] = simulation_time

    completion_times[robot["name"]] = simulation_time

    print(
        robot["name"]
        + " reached its goal in "
        + f"{simulation_time:.2f}"
        + " seconds."
    )


# =========================================================
# PATH FOLLOWING
# =========================================================

def get_preferred_velocity(robot):

    if robot["completed"]:
        return (0.0, 0.0)

    path = robot["path"]

    if not path:
        return (0.0, 0.0)

    while robot["waypoint_index"] < len(path):

        target_cell = path[robot["waypoint_index"]]
        target_position = cell_to_pixel(target_cell)

        remaining = distance(
            robot["position"],
            target_position
        )

        if remaining < 5:

            robot["waypoint_index"] += 1
            robot["steps"] += 1

        else:
            break

    if robot["waypoint_index"] >= len(path):

        mark_robot_completed(robot)
        return (0.0, 0.0)

    target_cell = path[robot["waypoint_index"]]
    target_position = cell_to_pixel(target_cell)

    direction = normalize((
        target_position[0] - robot["position"][0],
        target_position[1] - robot["position"][1]
    ))

    remaining = distance(
        robot["position"],
        target_position
    )

    speed = min(MAX_SPEED, remaining * 2.0)

    return multiply(direction, speed)


# =========================================================
# ORCA NEIGHBORS
# =========================================================

def get_neighbors(robot_index, preferred_velocity):

    neighbors = []

    current_robot = robots[robot_index]

    for other_index, other in enumerate(robots):

        if other_index == robot_index:
            continue

        if other["completed"]:
            continue

        responsibility = (
            0.0 if robot_index < other_index else 1.0
        )

        neighbors.append({
            "position": other["position"],
            "velocity": other["velocity"],
            "radius": ROBOT_RADIUS,
            "responsibility": responsibility
        })

    if forklift["active"]:

        predicted_distance = closest_approach_distance(
            current_robot["position"],
            preferred_velocity,
            forklift["position"],
            forklift["velocity"],
            ORCA_TIME_HORIZON
        )

        relevant_distance = (
            FORKLIFT_SAFE_DISTANCE + FORKLIFT_RELEVANCE_MARGIN
        )

        if predicted_distance <= relevant_distance:

            neighbors.append({
                "position": forklift["position"],
                "velocity": forklift["velocity"],
                "radius": FORKLIFT_RADIUS,
                "responsibility": 1.0
            })

    return neighbors


# =========================================================
# PRIORITY-BASED SAFETY ARBITRATION
# =========================================================

def resolve_robot_conflicts(safe_velocities, dt):

    for i in range(len(robots)):

        for j in range(i + 1, len(robots)):

            if robots[i]["completed"] or robots[j]["completed"]:
                continue

            if not pair_would_collide(
                robots[i],
                robots[j],
                safe_velocities[i],
                safe_velocities[j],
                dt
            ):
                continue

            safe_velocities[j] = (0.0, 0.0)

            if not pair_would_collide(
                robots[i],
                robots[j],
                safe_velocities[i],
                safe_velocities[j],
                dt
            ):
                continue

            resolved = False

            for factor in (0.75, 0.5, 0.25, 0.0):

                candidate = (
                    safe_velocities[i][0] * factor,
                    safe_velocities[i][1] * factor
                )

                if not pair_would_collide(
                    robots[i],
                    robots[j],
                    candidate,
                    safe_velocities[j],
                    dt
                ):

                    safe_velocities[i] = candidate
                    resolved = True
                    break

            if not resolved:

                safe_velocities[i] = (0.0, 0.0)
                safe_velocities[j] = (0.0, 0.0)

    return safe_velocities


def resolve_forklift_conflicts(safe_velocities, dt):

    if not forklift["active"]:
        return safe_velocities

    for i, robot in enumerate(robots):

        if robot["completed"]:
            continue

        if not forklift_would_collide(
            robot,
            safe_velocities[i],
            dt
        ):
            continue

        original = safe_velocities[i]
        resolved = False

        for factor in (0.75, 0.5, 0.25, 0.0):

            candidate = (
                original[0] * factor,
                original[1] * factor
            )

            if not forklift_would_collide(
                robot,
                candidate,
                dt
            ):

                safe_velocities[i] = candidate
                resolved = True
                break

        if not resolved:
            safe_velocities[i] = (0.0, 0.0)

        if safe_velocities[i] == (0.0, 0.0):
            forklift["stopped_events"] += 1

    return safe_velocities


# =========================================================
# MAIN ROBOT UPDATE
# =========================================================

def update_robots(dt):

    global total_distance_travelled

    preferred_velocities = []

    for robot in robots:

        preferred_velocities.append(
            get_preferred_velocity(robot)
        )

    orca_velocities = []

    for i, robot in enumerate(robots):

        if robot["completed"]:

            orca_velocities.append((0.0, 0.0))
            continue

        neighbors = get_neighbors(
            i,
            preferred_velocities[i]
        )

        adjusted_velocity = orca.calculate_velocity(
            robot["position"],
            preferred_velocities[i],
            neighbors,
            current_velocity=robot["velocity"]
        )

        orca_velocities.append(adjusted_velocity)

    safe_velocities = list(orca_velocities)

    # Static obstacle safety check
    for i, robot in enumerate(robots):

        if robot["completed"]:
            continue

        if not segment_is_free(
            robot["position"],
            safe_velocities[i],
            dt
        ):

            safe_velocities[i] = (0.0, 0.0)

    # AMR-to-AMR safety
    safe_velocities = resolve_robot_conflicts(
        safe_velocities,
        dt
    )

    # Forklift safety
    safe_velocities = resolve_forklift_conflicts(
        safe_velocities,
        dt
    )

    # Final static obstacle check
    for i, robot in enumerate(robots):

        if robot["completed"]:
            continue

        if not segment_is_free(
            robot["position"],
            safe_velocities[i],
            dt
        ):

            safe_velocities[i] = (0.0, 0.0)

    # Move AMRs and measure actual travelled distance
    for i, robot in enumerate(robots):

        if robot["completed"]:
            robot["velocity"] = (0.0, 0.0)
            continue

        velocity = safe_velocities[i]

        old_position = robot["position"]

        new_position = (
            old_position[0] + velocity[0] * dt,
            old_position[1] + velocity[1] * dt
        )

        if is_position_free(new_position):

            actual_distance = distance(
                old_position,
                new_position
            )

            robot["position"] = new_position
            robot["velocity"] = velocity

            robot["distance_travelled"] += actual_distance
            total_distance_travelled += actual_distance

        else:

            robot["velocity"] = (0.0, 0.0)

        if (
            distance(
                robot["position"],
                cell_to_pixel(robot["goal"])
            ) < 8
        ):

            mark_robot_completed(robot)

    # Measure actual overlaps after movement.
    detect_actual_collisions()

    check_for_stuck_robots(dt)


# =========================================================
# DRAWING
# =========================================================

def draw_grid():

    screen.fill(WHITE)

    for x in range(COLS + 1):

        pygame.draw.line(
            screen,
            GREY,
            (x * CELL_SIZE, 0),
            (x * CELL_SIZE, HEIGHT)
        )

    for y in range(ROWS + 1):

        pygame.draw.line(
            screen,
            GREY,
            (0, y * CELL_SIZE),
            (GRID_WIDTH, y * CELL_SIZE)
        )

    for ox, oy in STATIC_OBSTACLES:

        rect = pygame.Rect(
            ox * CELL_SIZE,
            oy * CELL_SIZE,
            CELL_SIZE,
            CELL_SIZE
        )

        pygame.draw.rect(screen, DARK_GREY, rect)
        pygame.draw.rect(screen, BLACK, rect, 1)


def draw_paths():

    for robot in robots:

        if len(robot["path"]) < 2:
            continue

        points = [
            cell_to_pixel(cell)
            for cell in robot["path"]
        ]

        if len(points) >= 2:

            pygame.draw.lines(
                screen,
                robot["color"],
                False,
                points,
                2
            )


def draw_goals():

    for robot in robots:

        goal_position = cell_to_pixel(robot["goal"])

        pygame.draw.circle(
            screen,
            robot["color"],
            (int(goal_position[0]), int(goal_position[1])),
            12,
            3
        )

        label = SMALL_FONT.render(
            robot["name"] + " Goal",
            True,
            BLACK
        )

        screen.blit(
            label,
            (
                goal_position[0] - 28,
                goal_position[1] + 13
            )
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

        pygame.draw.circle(
            screen,
            BLACK,
            (int(x), int(y)),
            ROBOT_RADIUS,
            2
        )

        label = SMALL_FONT.render(
            robot["name"],
            True,
            BLACK
        )

        screen.blit(
            label,
            (int(x) - 25, int(y) - 27)
        )


def draw_forklift():

    if not forklift["active"]:
        return

    x, y = forklift["position"]

    pygame.draw.circle(
        screen,
        YELLOW,
        (int(x), int(y)),
        FORKLIFT_RADIUS
    )

    pygame.draw.circle(
        screen,
        BLACK,
        (int(x), int(y)),
        FORKLIFT_RADIUS,
        2
    )

    pygame.draw.line(
        screen,
        BLACK,
        (int(x) - 7, int(y)),
        (int(x) + 7, int(y)),
        3
    )

    label = SMALL_FONT.render(
        "Forklift",
        True,
        BLACK
    )

    screen.blit(
        label,
        (int(x) - 27, int(y) - 30)
    )


# =========================================================
# INFORMATION PANEL
# =========================================================

def draw_panel():

    panel_x = GRID_WIDTH

    pygame.draw.rect(
        screen,
        PANEL_COLOR,
        (panel_x, 0, PANEL_WIDTH, HEIGHT)
    )

    y = 13

    def draw_line(text, color=WHITE, font=SMALL_FONT, indent=18):

        nonlocal y

        rendered = font.render(text, True, color)

        screen.blit(
            rendered,
            (panel_x + indent, y)
        )

        y += 19

    def draw_separator():

        nonlocal y

        pygame.draw.line(
            screen,
            GREY,
            (panel_x + 15, y + 2),
            (WIDTH - 15, y + 2)
        )

        y += 12

    draw_line("MULTI-AMR FLEET", YELLOW, TITLE_FONT)
    y += 5

    draw_line("SIMULATION STATUS", YELLOW, FONT)

    for robot in robots:

        state = (
            "COMPLETED"
            if robot["completed"]
            else "MOVING"
        )

        if (
            not robot["completed"]
            and robot["stuck_timer"] > 1.0
        ):

            state = "WAITING"

        draw_line(robot["name"] + "  |  " + state, robot["color"])

        draw_line(
            "Distance: "
            + f'{robot["distance_travelled"]:.1f}'
            + " px",
            LIGHT_GREY,
            indent=28
        )

        draw_line(
            "CBS replans: " + str(robot["replans"]),
            LIGHT_GREY,
            indent=28
        )

        if robot["completion_time"] is not None:

            draw_line(
                "Time: "
                + f'{robot["completion_time"]:.1f}'
                + " s",
                LIGHT_GREY,
                indent=28
            )

        y += 3

    draw_separator()

    draw_line("PERFORMANCE METRICS", YELLOW, FONT)

    completed_count = sum(
        1 for robot in robots
        if robot["completed"]
    )

    draw_line(
        "Task completion: "
        + str(completed_count)
        + "/3  ("
        + f"{completion_percentage():.0f}"
        + "%)",
        GREEN
    )

    draw_line(
        "Collision events: "
        + str(total_collision_events),
        RED if total_collision_events else GREEN
    )

    draw_line(
        "CBS recoveries: "
        + str(successful_cbs_recoveries),
        WHITE
    )

    draw_line(
        "Fleet distance: "
        + f"{total_distance_travelled:.1f}"
        + " px",
        WHITE
    )

    avg_time = average_completion_time()

    if avg_time is None:
        avg_text = "Average time: N/A"
    else:
        avg_text = "Average time: " + f"{avg_time:.1f}" + " s"

    draw_line(avg_text, WHITE)

    draw_line(
        "Simulation time: "
        + f"{simulation_time:.1f}"
        + " s",
        LIGHT_GREY
    )

    draw_separator()

    draw_line("COLLISION AVOIDANCE", YELLOW, FONT)

    draw_line("ORCA: ACTIVE", GREEN)

    draw_line(
        "Priority: AMR 1 > 2 > 3",
        WHITE
    )

    if forklift["active"]:
        forklift_status = "CROSSING"
    elif forklift.get("passed", False):
        forklift_status = "PASSED"
    else:
        forklift_status = "WAITING"

    draw_line(
        "Forklift: " + forklift_status,
        YELLOW
    )

    draw_line(
        "Safety stops: "
        + str(forklift["stopped_events"]),
        LIGHT_GREY
    )

    draw_separator()

    draw_line("CONTROLS", YELLOW, FONT)

    draw_line("SPACE : Pause / Resume")
    draw_line("R : Restart simulation")
    draw_line("E : Export CSV results")
    draw_line("ESC : Exit")

    if completed_count == len(robots):

        draw_separator()

        draw_line("ALL TASKS COMPLETED!", GREEN, FONT)



def export_results():

    os.makedirs("results", exist_ok=True)

    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")

    filename = os.path.join(
        "results",
        f"experiment_{timestamp}.csv"
    )

    summary_file = os.path.join(
        "results",
        "experiment_summary.csv"
    )

    completed_count = sum(
        1 for robot in robots if robot["completed"]
    )

    avg_time = average_completion_time()

    # Detailed report
    with open(filename, "w", newline="", encoding="utf-8") as file:

        writer = csv.writer(file)

        writer.writerow(["AMR", "Status", "Distance (pixels)",
                         "Completion Time (seconds)", "CBS Replans"])

        for robot in robots:

            writer.writerow([
                robot["name"],
                "Completed" if robot["completed"] else "Incomplete",
                round(robot["distance_travelled"], 2),
                round(robot["completion_time"], 2)
                if robot["completion_time"] is not None else "N/A",
                robot["replans"]
            ])

    # Combined experiment summary
    summary_exists = os.path.exists(summary_file)

    with open(summary_file, "a", newline="", encoding="utf-8") as file:

        writer = csv.writer(file)

        if not summary_exists:
            writer.writerow([
                "Experiment",
                "Forklift Speed",
                "Completion Rate (%)",
                "Completed AMRs",
                "Collision Events",
                "CBS Recoveries",
                "Fleet Distance (pixels)",
                "Average Completion Time (seconds)",
                "Simulation Time (seconds)"
            ])

        writer.writerow([
            timestamp,
            forklift["speed"],
            round(completion_percentage(), 2),
            f"{completed_count}/3",
            total_collision_events,
            successful_cbs_recoveries,
            round(total_distance_travelled, 2),
            round(avg_time, 2) if avg_time is not None else "N/A",
            round(simulation_time, 2)
        ])

    print("\nExperiment exported successfully!")
    print("Detailed report:", filename)
    print("Combined summary:", summary_file)

# =========================================================
# RESET
# =========================================================

def reset_simulation():

    global robots
    global forklift
    global crossing_point
    global simulation_time
    global last_global_replan
    global total_collision_events
    global collision_pairs_current
    global successful_cbs_recoveries
    global total_distance_travelled
    global completion_times

    paths = calculate_initial_paths()

    if paths is None:
        return

    robots = []

    for i, config in enumerate(ROBOT_CONFIG):

        start_position = cell_to_pixel(config["start"])

        robots.append({
            "name": config["name"],
            "start": config["start"],
            "goal": config["goal"],
            "color": config["color"],

            "position": start_position,
            "velocity": (0.0, 0.0),

            "path": list(paths[i]),
            "waypoint_index": 1,

            "completed": False,
            "steps": 0,

            "distance_travelled": 0.0,
            "completion_time": None,

            "stuck_timer": 0.0,
            "last_position": start_position,

            "replans": 0
        })

    crossing_point = choose_forklift_crossing_point()

    forklift = {
        "position": (
            crossing_point[0],
            -FORKLIFT_RADIUS - 2
        ),

        "velocity": (0.0, 0.0),

        "target_y": HEIGHT + FORKLIFT_RADIUS + 2,

        "speed": 150,

        "active": False,
        "passed": False,

        "timer": 0.0,

        "stopped_events": 0
    }

    simulation_time = 0.0
    last_global_replan = -10.0

    total_collision_events = 0
    collision_pairs_current = set()

    successful_cbs_recoveries = 0
    total_distance_travelled = 0.0

    completion_times = {
        config["name"]: None
        for config in ROBOT_CONFIG
    }

    print("Simulation and performance metrics reset.")


# =========================================================
# MAIN LOOP
# =========================================================

running = True
paused = False

while running:

    dt = min(clock.tick(FPS) / 1000.0, 0.04)

    for event in pygame.event.get():

        if event.type == pygame.QUIT:
            running = False

        if event.type == pygame.KEYDOWN:

            if event.key == pygame.K_ESCAPE:
                running = False

            elif event.key == pygame.K_SPACE:
                paused = not paused

            elif event.key == pygame.K_r:
                reset_simulation()
            elif event.key == pygame.K_e:
                export_results()

    if not paused:

        simulation_time += dt

        update_forklift(dt)
        update_robots(dt)

    draw_grid()
    draw_paths()
    draw_goals()
    draw_forklift()
    draw_robots()
    draw_panel()

    if paused:

        pause_text = TITLE_FONT.render(
            "PAUSED",
            True,
            RED
        )

        screen.blit(
            pause_text,
            (GRID_WIDTH // 2 - 45, 15)
        )

    pygame.display.flip()


pygame.quit()
sys.exit()
