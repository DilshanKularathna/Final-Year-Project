"""Grid A* navigation with rack inflation and human/robot clearance zones."""

from heapq import heappop, heappush
from math import hypot, inf, sqrt

from social import ROBOT_RADIUS, intersects


class WarehousePlanner:
    def __init__(self, resolution: float = 0.1):
        self.resolution = float(resolution)
        self.world_min = -3.7
        self.world_max = 3.7
        self.grid_size = int(round((self.world_max - self.world_min) / self.resolution)) + 1
        self.robot_radius = sqrt(2.0) * 0.085
        self.human_safety_radius = 0.8
        self.other_robot_radius = 0.28
        self.static_rectangles = (
            (-2.2, -0.2, 0.25, 0.95),
            (-2.2, -0.2, -0.77, -0.07),
            (1.4, 2.2, 0.0, 2.4),
        )
        self.static_occupancy = self._build_static_occupancy()

    def _to_cell(self, point):
        return tuple(
            int(round((float(value) - self.world_min) / self.resolution))
            for value in point
        )

    def _to_world(self, cell):
        return (
            self.world_min + cell[0] * self.resolution,
            self.world_min + cell[1] * self.resolution,
        )

    def _inside_grid(self, cell):
        return 0 <= cell[0] < self.grid_size and 0 <= cell[1] < self.grid_size

    def _build_static_occupancy(self):
        blocked = set()
        radius = self.robot_radius
        for ix in range(self.grid_size):
            for iy in range(self.grid_size):
                x, y = self._to_world((ix, iy))
                for xmin, xmax, ymin, ymax in self.static_rectangles:
                    if xmin - radius <= x <= xmax + radius and ymin - radius <= y <= ymax + radius:
                        blocked.add((ix, iy))
                        break
        return blocked

    def _blocked(self, cell, human_position, other_robots, start_cell):
        if not self._inside_grid(cell) or cell in self.static_occupancy:
            return True
        if cell == start_cell:
            return False
        x, y = self._to_world(cell)
        if human_position is not None:
            if hypot(x - human_position[0], y - human_position[1]) < self.human_safety_radius + self.robot_radius:
                return True
        for other in other_robots:
            if hypot(x - other[0], y - other[1]) < self.other_robot_radius:
                return True
        return False

    def start_block_reasons(self, start, human_position=None, other_robots=()):
        """Return dynamic/static zones containing a robot's current pose."""
        cell = self._to_cell(start)
        if not self._inside_grid(cell):
            return ["outside_grid"]
        reasons = []
        if cell in self.static_occupancy:
            reasons.append("static_obstacle")
        if human_position is not None:
            if hypot(start[0] - human_position[0], start[1] - human_position[1]) < (
                self.human_safety_radius + self.robot_radius
            ):
                reasons.append("human_clearance")
        if any(
            hypot(start[0] - other[0], start[1] - other[1]) < self.other_robot_radius
            for other in other_robots
        ):
            reasons.append("robot_clearance")
        return reasons

    def plan(self, start, goal, human_position=None, other_robots=(), zone=None, entry_penalty=0.0):
        """entry_penalty (in grid cells) is added each time a path enters zone."""
        start_cell = self._to_cell(start)
        goal_cell = self._to_cell(goal)
        if not self._inside_grid(start_cell) or not self._inside_grid(goal_cell):
            return None
        if goal_cell in self.static_occupancy:
            return None

        human = None if human_position is None else tuple(map(float, human_position))
        others = tuple(tuple(map(float, p)) for p in other_robots)
        inside_cache = {}

        def in_zone(cell):
            if cell not in inside_cache:
                inside_cache[cell] = intersects(self._to_world(cell), zone, ROBOT_RADIUS)
            return inside_cache[cell]

        frontier = [(0.0, start_cell)]
        came_from = {start_cell: None}
        cost_so_far = {start_cell: 0.0}
        directions = (
            (-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
            (-1, -1, sqrt(2.0)), (-1, 1, sqrt(2.0)),
            (1, -1, sqrt(2.0)), (1, 1, sqrt(2.0)),
        )

        while frontier:
            _, current = heappop(frontier)
            if current == goal_cell:
                break
            for dx, dy, step_cost in directions:
                neighbor = (current[0] + dx, current[1] + dy)
                if self._blocked(neighbor, human, others, start_cell):
                    continue
                if dx and dy:
                    side_a = (current[0] + dx, current[1])
                    side_b = (current[0], current[1] + dy)
                    if self._blocked(side_a, human, others, start_cell) or self._blocked(side_b, human, others, start_cell):
                        continue
                new_cost = cost_so_far[current] + step_cost
                if zone is not None and entry_penalty and in_zone(neighbor) and not in_zone(current):
                    new_cost += entry_penalty
                if new_cost < cost_so_far.get(neighbor, inf):
                    cost_so_far[neighbor] = new_cost
                    heuristic = hypot(goal_cell[0] - neighbor[0], goal_cell[1] - neighbor[1])
                    heappush(frontier, (new_cost + heuristic, neighbor))
                    came_from[neighbor] = current

        if goal_cell not in came_from:
            return None

        cells = []
        current = goal_cell
        while current is not None:
            cells.append(current)
            current = came_from[current]
        cells.reverse()
        path = [tuple(map(float, start))]
        path.extend(self._to_world(cell) for cell in cells[1:])
        if hypot(path[-1][0] - goal[0], path[-1][1] - goal[1]) > 1e-6:
            path.append(tuple(map(float, goal)))
        return path

    @staticmethod
    def path_length(path):
        if not path or len(path) < 2:
            return 0.0 if path else inf
        return sum(hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(path, path[1:]))

    def safety_cost(self, path, human_position):
        if not path or human_position is None:
            return inf if not path else 0.0
        clearance = min(hypot(p[0] - human_position[0], p[1] - human_position[1]) for p in path)
        return max(0.0, 1.35 - clearance) * 4.0

    @staticmethod
    def aisle_width(left_range: float, right_range: float, robot_width: float = 0.17):
        if left_range >= 2.99 or right_range >= 2.99:
            return inf
        return left_range + right_range + robot_width

    def is_narrow_aisle(self, left_range: float, right_range: float, threshold: float = 0.45):
        return self.aisle_width(left_range, right_range) < threshold
