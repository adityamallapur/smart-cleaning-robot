
from robot_navigation.map_reader import MapReader
from robot_navigation.astar_planner import AStarPlanner

MAP_PATH = (
    "/home/aditya/smart_cleaning_ws/maps/arena_map_new.yaml"
)

map_reader = MapReader(MAP_PATH)
planner = AStarPlanner(map_reader)

# Find two free cells for an initial software test.
free_cells = [
    (r, c)
    for r in range(map_reader.height)
    for c in range(map_reader.width)
    if map_reader.is_free(r, c)
]

start = free_cells[0]
goal = free_cells[-1]

print("Start grid:", start)
print("Goal grid:", goal)

path = planner.plan(start, goal)

if path:
    print("A* SUCCESS!")
    print("Path length:", len(path))
    print("Start world:", map_reader.grid_to_world(*start))
    print("Goal world:", map_reader.grid_to_world(*goal))
else:
    print("No path found between these cells.")
