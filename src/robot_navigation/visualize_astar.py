
import matplotlib.pyplot as plt
import numpy as np

from matplotlib.colors import ListedColormap

from robot_navigation.map_reader import MapReader
from robot_navigation.astar_planner import AStarPlanner

MAP_PATH = (
    "/home/aditya/smart_cleaning_ws/maps/arena_map_new.yaml"
)

map_reader = MapReader(MAP_PATH)
planner = AStarPlanner(map_reader)

# Temporary test coordinates
start = (2, 78)
goal = (97, 27)

path = planner.plan(start, goal)

if path is None:
    print("No path found!")
    raise SystemExit(1)

# Display map:
# Unknown = gray, free = white, occupied = black.
display_map = np.zeros(
    (map_reader.height, map_reader.width),
    dtype=np.uint8
)

display_map[map_reader.grid == -1] = 0
display_map[map_reader.grid == 0] = 1
display_map[map_reader.grid == 100] = 2

colors = ["gray", "white", "black"]
cmap = ListedColormap(colors)

plt.figure(figsize=(10, 8))

plt.imshow(
    display_map,
    cmap=cmap,
    origin="upper",
    interpolation="nearest"
)

path_rows = [point[0] for point in path]
path_cols = [point[1] for point in path]

plt.plot(
    path_cols,
    path_rows,
    color="red",
    linewidth=2,
    label="A* Path"
)

plt.scatter(
    start[1], start[0],
    color="green",
    s=100,
    label="Start"
)

plt.scatter(
    goal[1], goal[0],
    color="blue",
    s=100,
    label="Goal"
)

plt.title("Smart Cleaning Robot - A* Path Planning")
plt.xlabel("Map Columns")
plt.ylabel("Map Rows")
plt.legend()
plt.grid(False)
plt.tight_layout()
plt.show()
