import heapq
import math

from config import (
    ARENA_WIDTH_MM,
    ARENA_HEIGHT_MM,
    GRID_RES_MM,
    ROBOT_RADIUS_MM,
    OBSTACLE_CLEARANCE_MM,
    ARENA_BOUNDARY_CLEARANCE_MM,
)


def _distance(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def _to_grid(point):
    return (
        int(round(point[0] / GRID_RES_MM)),
        int(round(point[1] / GRID_RES_MM)),
    )


def _to_world(node):
    return (
        node[0] * GRID_RES_MM,
        node[1] * GRID_RES_MM,
    )


def _is_valid(node, obstacles):
    x, y = _to_world(node)

    margin = ARENA_BOUNDARY_CLEARANCE_MM

    if not (
        margin <= x <= ARENA_WIDTH_MM - margin
        and margin <= y <= ARENA_HEIGHT_MM - margin
    ):
        return False

    clearance = ROBOT_RADIUS_MM + OBSTACLE_CLEARANCE_MM

    for ox, oy in obstacles:
        if math.hypot(x - ox, y - oy) < clearance:
            return False

    return True


def astar_path(start, goal, obstacles):
    """
    Return an A* path as a list of (x, y) world coordinates.
    Returns None if no route can be found.
    """

    start_node = _to_grid(start)
    goal_node = _to_grid(goal)

    if not _is_valid(start_node, obstacles):
        raise ValueError("Robot start position is inside an unsafe area.")

    if not _is_valid(goal_node, obstacles):
        raise ValueError("Goal is too close to an obstacle or arena boundary.")

    directions = [
        (-1, 0, 1.0),
        (1, 0, 1.0),
        (0, -1, 1.0),
        (0, 1, 1.0),
        (-1, -1, math.sqrt(2)),
        (-1, 1, math.sqrt(2)),
        (1, -1, math.sqrt(2)),
        (1, 1, math.sqrt(2)),
    ]

    open_heap = [(0.0, start_node)]
    came_from = {}
    g_score = {start_node: 0.0}
    closed = set()

    while open_heap:
        _, current = heapq.heappop(open_heap)

        if current in closed:
            continue

        if current == goal_node:
            path = [current]

            while current in came_from:
                current = came_from[current]
                path.append(current)

            path.reverse()
            world_path = [_to_world(node) for node in path]

            # Preserve the exact measured start and destination.
            if world_path:
                world_path[0] = (float(start[0]), float(start[1]))
                world_path[-1] = (float(goal[0]), float(goal[1]))

            return world_path

        closed.add(current)

        for dx, dy, movement_cost in directions:
            neighbor = (current[0] + dx, current[1] + dy)

            if neighbor in closed or not _is_valid(neighbor, obstacles):
                continue

            # Prevent diagonal movement through blocked corners.
            if dx and dy:
                if (
                    not _is_valid((current[0] + dx, current[1]), obstacles)
                    or not _is_valid((current[0], current[1] + dy), obstacles)
                ):
                    continue

            tentative_g = g_score[current] + movement_cost

            if tentative_g >= g_score.get(neighbor, float("inf")):
                continue

            came_from[neighbor] = current
            g_score[neighbor] = tentative_g

            heuristic = math.hypot(
                goal_node[0] - neighbor[0],
                goal_node[1] - neighbor[1],
            )

            heapq.heappush(
                open_heap,
                (tentative_g + heuristic, neighbor),
            )

    return None