
import heapq
import math
import itertools


class DStarLite:

    def __init__(self, grid, start, goal):

        self.grid = grid
        self.rows = len(grid)
        self.cols = len(grid[0])

        self.start = start
        self.last = start
        self.goal = goal

        self.km = 0

        self.g = {}
        self.rhs = {}

        self.open_heap = []
        self.open_keys = {}

        self.counter = itertools.count()

        self.rhs[self.goal] = 0

        self.push(self.goal, self.calculate_key(self.goal))

        self.compute_shortest_path()

    def get_g(self, node):
        return self.g.get(node, math.inf)

    def get_rhs(self, node):
        return self.rhs.get(node, math.inf)

    def heuristic(self, a, b):

        return (
            abs(a[0] - b[0]) +
            abs(a[1] - b[1])
        )

    def is_valid(self, node):

        x, y = node

        return (
            0 <= x < self.cols and
            0 <= y < self.rows and
            self.grid[y][x] == 0
        )

    def neighbors(self, node):

        x, y = node

        directions = [
            (0, 1),
            (0, -1),
            (1, 0),
            (-1, 0)
        ]

        result = []

        for dx, dy in directions:

            neighbor = (x + dx, y + dy)

            if self.is_valid(neighbor):
                result.append(neighbor)

        return result

    def cost(self, a, b):

        if not self.is_valid(a) or not self.is_valid(b):
            return math.inf

        return 1

    def calculate_key(self, node):

        minimum = min(
            self.get_g(node),
            self.get_rhs(node)
        )

        return (
            minimum + self.heuristic(self.start, node) + self.km,
            minimum
        )

    def push(self, node, key):

        self.open_keys[node] = key

        heapq.heappush(
            self.open_heap,
            (
                key[0],
                key[1],
                next(self.counter),
                node
            )
        )

    def clean_heap(self):

        while self.open_heap:

            k1, k2, _, node = self.open_heap[0]

            key = (k1, k2)

            if self.open_keys.get(node) == key:
                break

            heapq.heappop(self.open_heap)

    def top_key(self):

        self.clean_heap()

        if not self.open_heap:
            return (math.inf, math.inf)

        k1, k2, _, _ = self.open_heap[0]

        return (k1, k2)

    def pop(self):

        self.clean_heap()

        k1, k2, _, node = heapq.heappop(
            self.open_heap
        )

        self.open_keys.pop(node, None)

        return node, (k1, k2)

    def update_vertex(self, node):

        if node != self.goal:

            if self.is_valid(node):

                self.rhs[node] = min(
                    (
                        self.cost(node, neighbor) +
                        self.get_g(neighbor)
                    )
                    for neighbor in self.neighbors(node)
                ) if self.neighbors(node) else math.inf

            else:
                self.rhs[node] = math.inf

        self.open_keys.pop(node, None)

        if self.get_g(node) != self.get_rhs(node):

            self.push(
                node,
                self.calculate_key(node)
            )

    def compute_shortest_path(self):

        while (
            self.top_key() < self.calculate_key(self.start)
            or self.get_rhs(self.start) != self.get_g(self.start)
        ):

            if not self.open_heap:
                break

            old_key = self.top_key()

            node, popped_key = self.pop()

            new_key = self.calculate_key(node)

            if old_key < new_key:

                self.push(node, new_key)

            elif self.get_g(node) > self.get_rhs(node):

                self.g[node] = self.get_rhs(node)

                for neighbor in self.neighbors(node):
                    self.update_vertex(neighbor)

            else:

                self.g[node] = math.inf

                self.update_vertex(node)

                for neighbor in self.neighbors(node):
                    self.update_vertex(neighbor)

    def move_start(self, new_start):

        self.km += self.heuristic(
            self.last,
            new_start
        )

        self.last = new_start
        self.start = new_start

        self.compute_shortest_path()

    def update_obstacle(self, position, blocked=True):

        x, y = position

        if not (
            0 <= x < self.cols and
            0 <= y < self.rows
        ):
            return

        self.grid[y][x] = 1 if blocked else 0

        affected = [position]

        affected.extend([
            (x + 1, y),
            (x - 1, y),
            (x, y + 1),
            (x, y - 1)
        ])

        for node in affected:

            if (
                0 <= node[0] < self.cols and
                0 <= node[1] < self.rows
            ):
                self.update_vertex(node)

        self.compute_shortest_path()

    def get_path(self):

        if not self.is_valid(self.start):
            return []

        if self.start != self.goal and math.isinf(
            self.get_g(self.start)
        ):
            return []

        path = [self.start]

        current = self.start
        visited = {current}

        for _ in range(self.rows * self.cols):

            if current == self.goal:
                return path

            candidates = []

            for neighbor in self.neighbors(current):

                value = (
                    self.cost(current, neighbor) +
                    self.get_g(neighbor)
                )

                candidates.append((value, neighbor))

            if not candidates:
                return []

            best_value, next_node = min(candidates)

            if math.isinf(best_value):
                return []

            if next_node in visited:
                return []

            path.append(next_node)

            visited.add(next_node)
            current = next_node

        return []
