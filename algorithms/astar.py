
import heapq

def heuristic(a, b):
    return abs(a[0] - b[0]) + abs(a[1] - b[1])


def get_neighbors(position, grid):
    x, y = position

    directions = [
        (0, 1),
        (0, -1),
        (1, 0),
        (-1, 0)
    ]

    neighbors = []

    rows = len(grid)
    cols = len(grid[0])

    for dx, dy in directions:
        nx = x + dx
        ny = y + dy

        if 0 <= nx < cols and 0 <= ny < rows:
            if grid[ny][nx] == 0:
                neighbors.append((nx, ny))

    return neighbors


def astar(grid, start, goal):

    open_list = []

    heapq.heappush(
        open_list,
        (0, start)
    )

    came_from = {}

    g_score = {start: 0}

    visited = set()

    while open_list:

        current_f, current = heapq.heappop(open_list)

        if current in visited:
            continue

        visited.add(current)

        if current == goal:

            path = []

            while current in came_from:
                path.append(current)
                current = came_from[current]

            path.append(start)

            return path[::-1]

        for neighbor in get_neighbors(current, grid):

            tentative_g = g_score[current] + 1

            if tentative_g < g_score.get(neighbor, float("inf")):

                came_from[neighbor] = current

                g_score[neighbor] = tentative_g

                f_score = (
                    tentative_g +
                    heuristic(neighbor, goal)
                )

                heapq.heappush(
                    open_list,
                    (f_score, neighbor)
                )

    return []
