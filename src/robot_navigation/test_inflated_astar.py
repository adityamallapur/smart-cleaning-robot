
from collections import deque

from robot_navigation.map_reader import MapReader
from robot_navigation.astar_planner import AStarPlanner

MAP_PATH = (
    "/home/aditya/smart_cleaning_ws/maps/arena_map_new.yaml"
)

m = MapReader(MAP_PATH, inflation_radius=0.335)
planner = AStarPlanner(m)

directions = [
    (-1, 0), (1, 0), (0, -1), (0, 1),
    (-1, -1), (-1, 1), (1, -1), (1, 1)
]


def flood_fill(start):
    queue = deque([start])
    visited = {start}

    while queue:
        r, c = queue.popleft()

        for dr, dc in directions:
            nr, nc = r + dr, c + dc
            neighbor = (nr, nc)

            if neighbor in visited:
                continue

            if not m.is_free(nr, nc):
                continue

            if dr != 0 and dc != 0:
                if (
                    not m.is_free(r + dr, c)
                    or not m.is_free(r, c + dc)
                ):
                    continue

            visited.add(neighbor)
            queue.append(neighbor)

    return visited


# Find the largest connected safe region.
remaining = {
    (r, c)
    for r in range(m.height)
    for c in range(m.width)
    if m.is_free(r, c)
}

largest = set()

while remaining:
    component = flood_fill(next(iter(remaining)))
    remaining -= component

    if len(component) > len(largest):
        largest = component

print("Largest connected safe region:", len(largest))

if len(largest) < 2:
    print("Not enough connected safe cells.")
    raise SystemExit(1)

# Select a distant pair using two BFS passes.
def farthest(source):
    queue = deque([source])
    distances = {source: 0}

    while queue:
        current = queue.popleft()
        r, c = current

        for dr, dc in directions:
            nr, nc = r + dr, c + dc
            neighbor = (nr, nc)

            if neighbor in distances:
                continue

            if neighbor not in largest:
                continue

            if dr != 0 and dc != 0:
                if (
                    (r + dr, c) not in largest
                    or (r, c + dc) not in largest
                ):
                    continue

            distances[neighbor] = distances[current] + 1
            queue.append(neighbor)

    return max(distances, key=distances.get)


start = farthest(next(iter(largest)))
goal = farthest(start)

print("Start:", start)
print("Goal:", goal)

path = planner.plan(start, goal)

if path:
    print("INFLATED A* SUCCESS")
    print("Path cells:", len(path))
    print("Start world:", m.grid_to_world(*start))
    print("Goal world:", m.grid_to_world(*goal))
else:
    print("A* could not find a path.")
