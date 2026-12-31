
import heapq
import math

from config import (
    ARENA_WIDTH_MM,
    ARENA_HEIGHT_MM,
    GRID_RES_MM,
    ROBOT_RADIUS_MM,
    OBSTACLE_CLEARANCE_MM,
    ROBOT_CLEARANCE_MM,
    ARENA_BOUNDARY_CLEARANCE_MM,
)


NEIGHBORS = [
    (-1, 0, 1.0),
    (1, 0, 1.0),
    (0, -1, 1.0),
    (0, 1, 1.0),
    (-1, -1, math.sqrt(2)),
    (-1, 1, math.sqrt(2)),
    (1, -1, math.sqrt(2)),
    (1, 1, math.sqrt(2)),
]


class AStarPlanner:
    def __init__(self, resolution=None):
        self.resolution = float(
            resolution if resolution is not None else GRID_RES_MM
        )

        if self.resolution <= 0:
            raise ValueError("Grid resolution must be positive")

        self.boundary = (
            ARENA_BOUNDARY_CLEARANCE_MM
            + self.resolution * math.sqrt(2) / 2
        )

        self.x_count = int(
            math.floor(
                (ARENA_WIDTH_MM - 2 * self.boundary) / self.resolution
            )
        ) + 1

        self.y_count = int(
            math.floor(
                (ARENA_HEIGHT_MM - 2 * self.boundary) / self.resolution
            )
        ) + 1

        if self.x_count < 2 or self.y_count < 2:
            raise ValueError("Arena is too small for configured grid")

    def _grid_to_world(self, node):
        x = self.boundary + node[0] * self.resolution
        y = self.boundary + node[1] * self.resolution
        return float(x), float(y)

    def _world_to_grid(self, point):
        x, y = float(point[0]), float(point[1])

        if not math.isfinite(x) or not math.isfinite(y):
            raise ValueError("Non-finite coordinate")

        if (
            x < self.boundary
            or x > ARENA_WIDTH_MM - self.boundary
            or y < self.boundary
            or y > ARENA_HEIGHT_MM - self.boundary
        ):
            raise ValueError("Point outside safe arena boundaries")

        gx = int(round((x - self.boundary) / self.resolution))
        gy = int(round((y - self.boundary) / self.resolution))

        if not self._inside((gx, gy)):
            raise ValueError("Point outside planning grid")

        return gx, gy

    def _inside(self, node):
        x, y = node
        return (
            0 <= x < self.x_count
            and 0 <= y < self.y_count
        )

    @staticmethod
    def _distance(a, b):
        return math.hypot(a[0] - b[0], a[1] - b[1])

    def _build_occupancy(
        self,
        obstacles,
        other_robots,
    ):
        occupied = set()

        # Additional inflation accounts for grid discretization.
        grid_margin = self.resolution * math.sqrt(2) / 2

        obstacle_radius = (
            ROBOT_RADIUS_MM
            + OBSTACLE_CLEARANCE_MM
            + grid_margin
        )

        robot_radius = (
            2 * ROBOT_RADIUS_MM
            + ROBOT_CLEARANCE_MM
            + grid_margin
        )

        circles = []

        for obstacle in obstacles:
            if len(obstacle) < 2:
                raise ValueError("Invalid obstacle coordinate")

            x, y = float(obstacle[0]), float(obstacle[1])

            if not math.isfinite(x) or not math.isfinite(y):
                raise ValueError("Invalid obstacle coordinate")

            circles.append((x, y, obstacle_radius))

        for robot in other_robots:
            if len(robot) < 2:
                raise ValueError("Invalid robot coordinate")

            x, y = float(robot[0]), float(robot[1])

            if not math.isfinite(x) or not math.isfinite(y):
                raise ValueError("Invalid robot coordinate")

            circles.append((x, y, robot_radius))

        for gx in range(self.x_count):
            for gy in range(self.y_count):
                node = (gx, gy)
                wx, wy = self._grid_to_world(node)

                for cx, cy, radius in circles:
                    if math.hypot(wx - cx, wy - cy) <= radius:
                        occupied.add(node)
                        break

        return occupied

    def _heuristic(self, a, b):
        dx = abs(a[0] - b[0])
        dy = abs(a[1] - b[1])

        diagonal = min(dx, dy)
        straight = max(dx, dy) - diagonal

        return diagonal * math.sqrt(2) + straight

    def plan(
        self,
        start,
        goal,
        obstacles=None,
        other_robots=None,
    ):
        """
        Return a path as [(x_mm, y_mm), ...].

        Return None if the route is invalid or unreachable.

        obstacles:
            Iterable of (x_mm, y_mm).

        other_robots:
            Iterable of other robot (x_mm, y_mm) positions.
        """

        obstacles = obstacles or []
        other_robots = other_robots or []

        try:
            start_node = self._world_to_grid(start)
            goal_node = self._world_to_grid(goal)

            start_point = (float(start[0]), float(start[1]))
            goal_point = (float(goal[0]), float(goal[1]))

            occupied = self._build_occupancy(
                obstacles,
                other_robots,
            )

        except (TypeError, ValueError, IndexError):
            return None

        # Never silently relocate a blocked start or destination.
        if start_node in occupied or goal_node in occupied:
            return None

        if start_node == goal_node:
            if self._distance(start_point, goal_point) <= self.resolution:
                return [start_point, goal_point]
            return None

        open_heap = []
        counter = 0

        heapq.heappush(
            open_heap,
            (
                self._heuristic(start_node, goal_node),
                counter,
                start_node,
            ),
        )

        came_from = {}
        g_score = {start_node: 0.0}
        closed = set()

        while open_heap:
            _, _, current = heapq.heappop(open_heap)

            if current in closed:
                continue

            if current == goal_node:
                nodes = [current]

                while current in came_from:
                    current = came_from[current]
                    nodes.append(current)

                nodes.reverse()

                path = [
                    self._grid_to_world(node)
                    for node in nodes
                ]

                path[0] = start_point
                path[-1] = goal_point

                return path

            closed.add(current)

            for dx, dy, movement_cost in NEIGHBORS:
                neighbor = (
                    current[0] + dx,
                    current[1] + dy,
                )

                if not self._inside(neighbor):
                    continue

                if neighbor in occupied or neighbor in closed:
                    continue

                # Do not move diagonally between blocked cells.
                if dx != 0 and dy != 0:
                    side_a = (current[0] + dx, current[1])
                    side_b = (current[0], current[1] + dy)

                    if side_a in occupied or side_b in occupied:
                        continue

                tentative_g = (
                    g_score[current] + movement_cost
                )

                if tentative_g >= g_score.get(neighbor, math.inf):
                    continue

                came_from[neighbor] = current
                g_score[neighbor] = tentative_g

                counter += 1

                f_score = (
                    tentative_g
                    + self._heuristic(neighbor, goal_node)
                )

                heapq.heappush(
                    open_heap,
                    (f_score, counter, neighbor),
                )

        return None


planner = AStarPlanner()
