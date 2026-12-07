
import heapq
import itertools
from copy import deepcopy


# =====================================================
# HEURISTIC
# =====================================================

def heuristic(a, b):
    return abs(a[0] - b[0]) + abs(a[1] - b[1])


# =====================================================
# LOW LEVEL A* WITH TIME-BASED CONSTRAINTS
# =====================================================

def low_level_astar(grid, start, goal, constraints):

    if not grid or not grid[0]:
        return []

    rows = len(grid)
    cols = len(grid[0])

    # Find the latest constraint time.
    max_constraint_time = max(
        (c[1] for c in constraints),
        default=-1
    )

    settle_time = max_constraint_time + 1
    time_limit = settle_time + rows * cols * 2

    vertex_constraints = set()
    edge_constraints = set()

    for constraint in constraints:

        if constraint[0] == "vertex":

            _, t, pos = constraint
            vertex_constraints.add((t, pos))

        elif constraint[0] == "edge":

            _, t, p1, p2 = constraint
            edge_constraints.add((t, p1, p2))

    # Validate start and goal.
    sx, sy = start
    gx, gy = goal

    if not (0 <= sx < cols and 0 <= sy < rows):
        return []

    if not (0 <= gx < cols and 0 <= gy < rows):
        return []

    if grid[sy][sx] == 1 or grid[gy][gx] == 1:
        return []

    if (0, start) in vertex_constraints:
        return []

    initial = (start, 0)

    open_list = [
        (heuristic(start, goal), 0, start)
    ]

    g_score = {initial: 0}
    came_from = {}

    directions = [
        (0, 1),
        (0, -1),
        (1, 0),
        (-1, 0),
        (0, 0)
    ]

    while open_list:

        f, t, current = heapq.heappop(open_list)

        state = (current, t)

        if t != g_score.get(state):
            continue

        # Goal must remain valid until all relevant
        # constraints have passed.
        if current == goal and t >= settle_time:

            path = []
            current_state = state

            while current_state in came_from:

                path.append(current_state[0])
                current_state = came_from[current_state]

            path.append(start)

            return path[::-1]

        if t >= time_limit:
            continue

        x, y = current

        for dx, dy in directions:

            nx = x + dx
            ny = y + dy

            next_pos = (nx, ny)
            next_time = t + 1

            if not (0 <= nx < cols and 0 <= ny < rows):
                continue

            if grid[ny][nx] == 1:
                continue

            # Vertex constraint.
            if (next_time, next_pos) in vertex_constraints:
                continue

            # Edge constraint.
            if (t, current, next_pos) in edge_constraints:
                continue

            next_state = (next_pos, next_time)

            tentative_g = t + 1

            if tentative_g < g_score.get(
                next_state,
                float("inf")
            ):

                g_score[next_state] = tentative_g
                came_from[next_state] = state

                f_score = (
                    tentative_g +
                    heuristic(next_pos, goal)
                )

                heapq.heappush(
                    open_list,
                    (f_score, next_time, next_pos)
                )

    return []


# =====================================================
# CONFLICT DETECTION
# =====================================================

def detect_conflict(paths):

    if not paths or any(not path for path in paths):
        return None

    max_length = max(len(path) for path in paths)

    def position_at(path, t):

        return path[min(t, len(path) - 1)]

    # -------------------------------------------------
    # VERTEX CONFLICT
    # -------------------------------------------------

    for t in range(max_length):

        for i in range(len(paths)):

            for j in range(i + 1, len(paths)):

                pos_i = position_at(paths[i], t)
                pos_j = position_at(paths[j], t)

                if pos_i == pos_j:

                    return {
                        "type": "vertex",
                        "time": t,
                        "robots": (i, j),
                        "positions": (pos_i, pos_j)
                    }

    # -------------------------------------------------
    # EDGE-SWAP CONFLICT
    # -------------------------------------------------

    for t in range(max_length - 1):

        for i in range(len(paths)):

            for j in range(i + 1, len(paths)):

                i_now = position_at(paths[i], t)
                i_next = position_at(paths[i], t + 1)

                j_now = position_at(paths[j], t)
                j_next = position_at(paths[j], t + 1)

                if (
                    i_now == j_next
                    and i_next == j_now
                    and i_now != i_next
                ):

                    return {
                        "type": "edge",
                        "time": t,
                        "robots": (i, j),
                        "positions": (
                            (i_now, i_next),
                            (j_now, j_next)
                        )
                    }

    return None


# =====================================================
# INITIAL PATH VALIDATION
# =====================================================

def valid_initial_path(grid, path, start, goal):

    if not path:
        return False

    if path[0] != start or path[-1] != goal:
        return False

    rows = len(grid)
    cols = len(grid[0])

    for position in path:

        if (
            not isinstance(position, (tuple, list))
            or len(position) != 2
        ):
            return False

        x, y = position

        if not isinstance(x, int) or not isinstance(y, int):
            return False

        if not (0 <= x < cols and 0 <= y < rows):
            return False

        if grid[y][x] == 1:
            return False

    for i in range(1, len(path)):

        x1, y1 = path[i - 1]
        x2, y2 = path[i]

        distance = abs(x1 - x2) + abs(y1 - y2)

        # Allow a one-cell move or waiting.
        if distance > 1:
            return False

    return True


# =====================================================
# CONFLICT-BASED SEARCH
# =====================================================

def cbs(grid, robot_data, initial_paths=None):

    if not grid or not grid[0]:
        return None

    robot_count = len(robot_data)

    if robot_count == 0:
        return []

    rows = len(grid)
    cols = len(grid[0])

    # Validate robot positions.
    for robot in robot_data:

        if "start" not in robot or "goal" not in robot:
            return None

        for position in (robot["start"], robot["goal"]):

            x, y = position

            if not (0 <= x < cols and 0 <= y < rows):
                return None

            if grid[y][x] == 1:
                return None

    constraints = {
        i: [] for i in range(robot_count)
    }

    paths = []

    # -------------------------------------------------
    # USE INITIAL PATHS FROM D* LITE
    # -------------------------------------------------

    if initial_paths is not None:

        if len(initial_paths) != robot_count:
            return None

        for i, robot in enumerate(robot_data):

            path = initial_paths[i]

            if not valid_initial_path(
                grid,
                path,
                robot["start"],
                robot["goal"]
            ):

                return None

            paths.append(list(path))

    # -------------------------------------------------
    # OTHERWISE CALCULATE INITIAL A* PATHS
    # -------------------------------------------------

    else:

        for robot in robot_data:

            path = low_level_astar(
                grid,
                robot["start"],
                robot["goal"],
                []
            )

            if not path:
                return None

            paths.append(path)

    # -------------------------------------------------
    # CBS PRIORITY QUEUE
    # -------------------------------------------------

    counter = itertools.count()

    def calculate_cost(current_paths):

        return sum(
            len(path) - 1
            for path in current_paths
        )

    open_list = []

    heapq.heappush(
        open_list,
        (
            calculate_cost(paths),
            next(counter),
            constraints,
            paths
        )
    )

    max_nodes = 10000
    expanded = 0

    # -------------------------------------------------
    # MAIN CBS LOOP
    # -------------------------------------------------

    while open_list and expanded < max_nodes:

        cost, _, current_constraints, current_paths = (
            heapq.heappop(open_list)
        )

        expanded += 1

        conflict = detect_conflict(current_paths)

        # No conflicts: solution found.
        if conflict is None:

            print("CBS solution found!")
            print("Expanded nodes:", expanded)

            return current_paths

        robot_i, robot_j = conflict["robots"]
        t = conflict["time"]

        # -------------------------------------------------
        # CREATE TWO CONSTRAINT BRANCHES
        # -------------------------------------------------

        for robot_id in (robot_i, robot_j):

            new_constraints = deepcopy(current_constraints)

            if conflict["type"] == "vertex":

                position = conflict["positions"][
                    0 if robot_id == robot_i else 1
                ]

                new_constraint = (
                    "vertex",
                    t,
                    position
                )

            else:

                edge = conflict["positions"][
                    0 if robot_id == robot_i else 1
                ]

                new_constraint = (
                    "edge",
                    t,
                    edge[0],
                    edge[1]
                )

            if new_constraint in new_constraints[robot_id]:
                continue

            new_constraints[robot_id].append(
                new_constraint
            )

            new_paths = list(current_paths)

            robot = robot_data[robot_id]

            # Replan only the affected robot.
            new_path = low_level_astar(
                grid,
                robot["start"],
                robot["goal"],
                new_constraints[robot_id]
            )

            if not new_path:
                continue

            new_paths[robot_id] = new_path

            heapq.heappush(
                open_list,
                (
                    calculate_cost(new_paths),
                    next(counter),
                    new_constraints,
                    new_paths
                )
            )

    print("CBS could not find a solution.")
    print("Expanded nodes:", expanded)

    return None
