
import numpy as np

from robot_navigation.map_reader import MapReader

MAP_PATH = (
    "/home/aditya/smart_cleaning_ws/maps/arena_map_new.yaml"
)

m = MapReader(MAP_PATH, inflation_radius=0.335)

print("\nORIGINAL MAP")
print("Free:", np.sum(m.grid == 0))
print("Occupied:", np.sum(m.grid == 100))
print("Unknown:", np.sum(m.grid == -1))

print("\nINFLATED MAP")
print("Safe cells:", np.sum(~m.inflated_grid))
print("Blocked cells:", np.sum(m.inflated_grid))

print("\nInflation radius:", m.inflation_radius)
print("Inflation pixels:", m.inflation_pixels)
