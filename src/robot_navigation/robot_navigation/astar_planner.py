
import heapq
import math


class AStarPlanner:
    def __init__(self, map_reader):
        self.map = map_reader

        # Eight-direction movement.
        self.directions = [
            (-1, 0, 1.0),
            (1, 0, 1.0),
            (0, -1, 1.0),
            (0, 1, 1.0),
            (-1, -1, math.sqrt(2)),
            (-1, 1, math.sqrt(2)),
            (1, -1, math.sqrt(2)),
            (1, 1, math.sqrt(2)),
        ]

    def heuristic(self, a, b):
        return math.hypot(
            a[0] - b[0],
            a[1] - b[1]
        )

    def nearest_free(self, cell, max_radius=30):
        """Nearest cell not blocked by the inflated map (max 30 px = 0.6 m)."""
        best = None
        best_d = None
        r0, c0 = cell
        for dr in range(-max_radius, max_radius + 1):
            for dc in range(-max_radius, max_radius + 1):
                d = dr * dr + dc * dc
                if d > max_radius * max_radius:
                    continue
                if best_d is not None and d >= best_d:
                    continue
                if self.map.is_free(r0 + dr, c0 + dc):
                    best, best_d = (r0 + dr, c0 + dc), d
        return best

    def plan(self, start, goal):
        requested_start = start

        # The robot may start inside the wall safety margin (e.g. in a
        # corner). Plan from the nearest safe cell, then prepend the
        # real start so the path begins where the robot actually is.
        if not self.map.is_free(*start):
            start = self.nearest_free(start)
            if start is None:
                raise ValueError(
                    "Start is inside the wall margin and no safe cell "
                    "is within 0.6 m"
                )

        if not self.map.is_free(*goal):
            raise ValueError("Goal position is not free")

        open_list = []

        heapq.heappush(
            open_list,
            (0.0, start)
        )

        came_from = {}
        g_score = {start: 0.0}
        closed = set()

        while open_list:
            _, current = heapq.heappop(open_list)

            if current in closed:
                continue

            if current == goal:
                path = self.reconstruct_path(
                    came_from, current
                )
                if requested_start != start:
                    path.insert(0, requested_start)
                return path

            closed.add(current)

            for dr, dc, cost in self.directions:
                neighbor = (
                    current[0] + dr,
                    current[1] + dc
                )

                if neighbor in closed:
                    continue

                if not self.map.is_free(*neighbor):
                    continue

                # Prevent diagonal movement through blocked corners.
                if dr != 0 and dc != 0:
                    if (
                        not self.map.is_free(
                            current[0] + dr, current[1]
                        )
                        or not self.map.is_free(
                            current[0], current[1] + dc
                        )
                    ):
                        continue

                tentative_g = g_score[current] + cost

                if tentative_g < g_score.get(
                    neighbor, float("inf")
                ):
                    came_from[neighbor] = current
                    g_score[neighbor] = tentative_g

                    f_score = (
                        tentative_g
                        + self.heuristic(neighbor, goal)
                    )

                    heapq.heappush(
                        open_list,
                        (f_score, neighbor)
                    )

        return None

    def reconstruct_path(self, came_from, current):
        path = [current]

        while current in came_from:
            current = came_from[current]
            path.append(current)

        path.reverse()
        return path
