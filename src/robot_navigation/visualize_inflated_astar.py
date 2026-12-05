
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.colors import ListedColormap

from robot_navigation.map_reader import MapReader
from robot_navigation.astar_planner import AStarPlanner

MAP_PATH = (
    "/home/aditya/smart_cleaning_ws/maps/arena_map_new.yaml"
)

m = MapReader(MAP_PATH, inflation_radius=0.335)
planner = AStarPlanner(m)

start = (20, 71)
goal = (79, 34)

path = planner.plan(start, goal)

if path is None:
    print("No path found")
    raise SystemExit(1)

# Original occupancy map.
original = np.zeros(
    (m.height, m.width), dtype=np.uint8
)

original[m.grid == -1] = 0
original[m.grid == 0] = 1
original[m.grid == 100] = 2

# Inflated occupancy map.
inflated = np.zeros(
    (m.height, m.width), dtype=np.uint8
)

inflated[~m.inflated_grid] = 1
inflated[m.inflated_grid] = 2

colors = ["gray", "white", "black"]
cmap = ListedColormap(colors)

fig, axes = plt.subplots(1, 2, figsize=(14, 7))

for ax, data, title in zip(
    axes,
    [original, inflated],
    ["Original Map", "Inflated Map"]
):
    ax.imshow(
        data,
        cmap=cmap,
        origin="upper",
        interpolation="nearest"
    )

    rows = [p[0] for p in path]
    cols = [p[1] for p in path]

    ax.plot(cols, rows, "r-", linewidth=2, label="A* Path")

    ax.scatter(
        start[1], start[0],
        color="green", s=90, label="Start"
    )

    ax.scatter(
        goal[1], goal[0],
        color="blue", s=90, label="Goal"
    )

    ax.set_title(title)
    ax.set_xlabel("Map Columns")
    ax.set_ylabel("Map Rows")
    ax.legend()

plt.suptitle("Smart Cleaning Robot - Inflated A* Planning")
plt.tight_layout()
plt.show()
