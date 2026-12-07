
import math


# ---------------- VECTOR OPERATIONS ----------------

def add(a, b):
    return (a[0] + b[0], a[1] + b[1])


def sub(a, b):
    return (a[0] - b[0], a[1] - b[1])


def mul(a, scalar):
    return (a[0] * scalar, a[1] * scalar)


def dot(a, b):
    return a[0] * b[0] + a[1] * b[1]


def cross(a, b):
    return a[0] * b[1] - a[1] * b[0]


def length_sq(v):
    return dot(v, v)


def length(v):
    return math.sqrt(length_sq(v))


def normalize(v):
    magnitude = length(v)

    if magnitude < 1e-9:
        return (0.0, 0.0)

    return (v[0] / magnitude, v[1] / magnitude)


# ---------------- ORCA ----------------

class ORCA:

    def __init__(
        self,
        time_horizon=3.0,
        radius=25,
        max_speed=100,
        time_step=0.05
    ):
        self.time_horizon = time_horizon
        self.radius = radius
        self.max_speed = max_speed
        self.time_step = time_step

    # ---------------- BUILD ORCA LINE ----------------

    def build_orca_line(
        self,
        position,
        current_velocity,
        neighbor
    ):

        other_position = tuple(neighbor["position"])
        other_velocity = tuple(neighbor["velocity"])

        other_radius = neighbor.get("radius", self.radius)

        # 0.5 for another cooperative AMR.
        # 1.0 for a non-cooperative moving obstacle.
        responsibility = neighbor.get("responsibility", 0.5)

        responsibility = max(0.0, min(1.0, responsibility))

        relative_position = sub(other_position, position)
        relative_velocity = sub(current_velocity, other_velocity)

        distance_sq = length_sq(relative_position)

        combined_radius = self.radius + other_radius
        combined_radius_sq = combined_radius ** 2

        if distance_sq < 1e-9:
            relative_position = (1e-4, 0.0)
            distance_sq = 1e-8

        # Case 1: Objects are currently separated.
        if distance_sq > combined_radius_sq:

            inverse_horizon = 1.0 / self.time_horizon

            w = sub(
                relative_velocity,
                mul(relative_position, inverse_horizon)
            )

            w_length_sq = length_sq(w)
            dot_product = dot(w, relative_position)

            if (
                dot_product < 0
                and dot_product ** 2 > combined_radius_sq * w_length_sq
                and w_length_sq > 1e-9
            ):

                # Project onto the cutoff circle.

                w_length = math.sqrt(w_length_sq)
                unit_w = mul(w, 1.0 / w_length)

                direction = (unit_w[1], -unit_w[0])

                u = mul(
                    unit_w,
                    combined_radius * inverse_horizon - w_length
                )

            else:

                # Project onto one of the velocity-obstacle legs.

                leg = math.sqrt(
                    max(0.0, distance_sq - combined_radius_sq)
                )

                if cross(relative_position, w) > 0:

                    direction = (
                        (
                            relative_position[0] * leg
                            - relative_position[1] * combined_radius
                        ) / distance_sq,

                        (
                            relative_position[0] * combined_radius
                            + relative_position[1] * leg
                        ) / distance_sq
                    )

                else:

                    direction = (
                        -(
                            relative_position[0] * leg
                            + relative_position[1] * combined_radius
                        ) / distance_sq,

                        -(
                            -relative_position[0] * combined_radius
                            + relative_position[1] * leg
                        ) / distance_sq
                    )

                dot_product_2 = dot(relative_velocity, direction)

                u = sub(
                    mul(direction, dot_product_2),
                    relative_velocity
                )

        # Case 2: Objects are already overlapping.
        else:

            inverse_time_step = 1.0 / self.time_step

            w = sub(
                relative_velocity,
                mul(relative_position, inverse_time_step)
            )

            w_length = length(w)

            if w_length < 1e-9:

                unit_w = normalize(
                    mul(relative_position, -1)
                )

                if length_sq(unit_w) < 1e-9:
                    unit_w = (1.0, 0.0)

                w_length = 0.0

            else:
                unit_w = mul(w, 1.0 / w_length)

            direction = (unit_w[1], -unit_w[0])

            u = mul(
                unit_w,
                combined_radius * inverse_time_step - w_length
            )

        # Apply the responsibility factor.
        line_point = add(
            current_velocity,
            mul(u, responsibility)
        )

        return {
            "point": line_point,
            "direction": direction
        }

    # ---------------- FEASIBILITY ----------------

    def is_feasible(self, velocity, lines, epsilon=1e-6):

        if length_sq(velocity) > self.max_speed ** 2 + epsilon:
            return False

        for line in lines:

            point = line["point"]
            direction = line["direction"]

            if cross(
                direction,
                sub(point, velocity)
            ) > epsilon:
                return False

        return True

    # ---------------- LINE AND CIRCLE INTERSECTION ----------------

    def line_circle_intersections(self, line):

        point = line["point"]
        direction = line["direction"]

        projection = dot(point, direction)

        discriminant = (
            projection ** 2
            - (length_sq(point) - self.max_speed ** 2)
        )

        if discriminant < 0:
            return []

        root = math.sqrt(max(0.0, discriminant))

        t1 = -projection - root
        t2 = -projection + root

        return [
            add(point, mul(direction, t1)),
            add(point, mul(direction, t2))
        ]

    # ---------------- LINE INTERSECTION ----------------

    def line_intersection(self, line_a, line_b):

        p = line_a["point"]
        r = line_a["direction"]

        q = line_b["point"]
        s = line_b["direction"]

        denominator = cross(r, s)

        if abs(denominator) < 1e-9:
            return None

        t = cross(sub(q, p), s) / denominator

        return add(p, mul(r, t))

    # ---------------- VELOCITY OPTIMIZATION ----------------

    def optimize_velocity(self, preferred_velocity, lines):

        candidates = [preferred_velocity]

        preferred_speed = length(preferred_velocity)

        # Limit preferred velocity to maximum speed.
        if preferred_speed > self.max_speed:

            candidates.append(
                mul(
                    preferred_velocity,
                    self.max_speed / preferred_speed
                )
            )

        # Project onto ORCA lines.
        for line in lines:

            point = line["point"]
            direction = line["direction"]

            projection_distance = dot(
                sub(preferred_velocity, point),
                direction
            )

            projected = add(
                point,
                mul(direction, projection_distance)
            )

            candidates.append(projected)

            candidates.extend(
                self.line_circle_intersections(line)
            )

        # Intersections between ORCA lines.
        for i in range(len(lines)):

            for j in range(i + 1, len(lines)):

                intersection = self.line_intersection(
                    lines[i],
                    lines[j]
                )

                if intersection is not None:
                    candidates.append(intersection)

        # Closest point on the maximum-speed circle.
        if preferred_speed > 1e-9:

            candidates.append(
                mul(
                    preferred_velocity,
                    self.max_speed / preferred_speed
                )
            )

        # Keep only feasible candidates.
        feasible_candidates = [
            candidate
            for candidate in candidates
            if self.is_feasible(candidate, lines)
        ]

        if feasible_candidates:

            return min(
                feasible_candidates,
                key=lambda v: length_sq(
                    sub(v, preferred_velocity)
                )
            )

        # Fallback for infeasible or numerically difficult cases.
        def penalty(velocity):

            speed_excess = max(
                0.0,
                length(velocity) - self.max_speed
            )

            total = speed_excess ** 2 * 1000

            for line in lines:

                violation = cross(
                    line["direction"],
                    sub(line["point"], velocity)
                )

                total += max(0.0, violation) ** 2

            total += (
                length_sq(
                    sub(velocity, preferred_velocity)
                ) * 0.001
            )

            return total

        return min(candidates, key=penalty)

    # ---------------- MAIN VELOCITY CALCULATION ----------------

    def calculate_velocity(
        self,
        position,
        preferred_velocity,
        neighbors,
        current_velocity=(0.0, 0.0)
    ):

        position = tuple(position)
        preferred_velocity = tuple(preferred_velocity)
        current_velocity = tuple(current_velocity)

        lines = []

        for neighbor in neighbors:

            line = self.build_orca_line(
                position,
                current_velocity,
                neighbor
            )

            lines.append(line)

        return self.optimize_velocity(
            preferred_velocity,
            lines
        )
