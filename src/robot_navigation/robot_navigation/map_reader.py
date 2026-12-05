
import yaml
import numpy as np
from pathlib import Path
from PIL import Image


class MapReader:

    def __init__(self, yaml_path, inflation_radius=0.335):

        self.yaml_path = Path(yaml_path)

        with open(self.yaml_path, "r") as file:
            self.metadata = yaml.safe_load(file)

        self.resolution = float(self.metadata["resolution"])
        self.origin_x = float(self.metadata["origin"][0])
        self.origin_y = float(self.metadata["origin"][1])

        self.negate = int(self.metadata.get("negate", 0))
        self.occupied_thresh = float(
            self.metadata.get("occupied_thresh", 0.65)
        )
        self.free_thresh = float(
            self.metadata.get("free_thresh", 0.196)
        )

        image_path = self.yaml_path.parent / self.metadata["image"]

        image = np.asarray(
            Image.open(image_path).convert("L")
        )

        normalized = image.astype(np.float32) / 255.0

        if self.negate:
            occupied_probability = normalized
        else:
            occupied_probability = 1.0 - normalized

        self.height, self.width = image.shape

        self.grid = np.full(
            (self.height, self.width),
            -1,
            dtype=np.int8
        )

        self.grid[
            occupied_probability < self.free_thresh
        ] = 0

        self.grid[
            occupied_probability > self.occupied_thresh
        ] = 100

        # Robot footprint inflation
        self.inflation_radius = inflation_radius

        self.inflation_pixels = int(
            np.ceil(inflation_radius / self.resolution)
        )

        self.inflated_grid = self.inflate_obstacles()

        print(f"Loaded map: {self.width}x{self.height}")
        print(f"Resolution: {self.resolution} m/pixel")
        print(
            f"Inflation radius: {self.inflation_radius} m "
            f"({self.inflation_pixels} pixels)"
        )

    def inflate_obstacles(self):

        # Treat occupied AND unknown cells as obstacles.
        obstacles = self.grid == 100

        inflated = obstacles.copy()

        radius = self.inflation_pixels

        # Circular inflation using Euclidean distance.
        for dr in range(-radius, radius + 1):

            for dc in range(-radius, radius + 1):

                if dr * dr + dc * dc > radius * radius:
                    continue

                src_r_start = max(0, -dr)
                src_r_end = min(self.height, self.height - dr)

                src_c_start = max(0, -dc)
                src_c_end = min(self.width, self.width - dc)

                dst_r_start = src_r_start + dr
                dst_r_end = src_r_end + dr

                dst_c_start = src_c_start + dc
                dst_c_end = src_c_end + dc

                inflated[
                    dst_r_start:dst_r_end,
                    dst_c_start:dst_c_end
                ] |= obstacles[
                    src_r_start:src_r_end,
                    src_c_start:src_c_end
                ]

        return inflated

    def world_to_grid(self, x, y):

        col = int((x - self.origin_x) / self.resolution)

        row_from_bottom = int(
            (y - self.origin_y) / self.resolution
        )

        row = self.height - 1 - row_from_bottom

        if not (0 <= row < self.height):
            raise ValueError("World Y coordinate outside map")

        if not (0 <= col < self.width):
            raise ValueError("World X coordinate outside map")

        return row, col

    def grid_to_world(self, row, col):

        x = (
            self.origin_x
            + (col + 0.5) * self.resolution
        )

        y = (
            self.origin_y
            + (self.height - row - 0.5) * self.resolution
        )

        return x, y

    def is_free(self, row, col):

        if not (
            0 <= row < self.height
            and 0 <= col < self.width
        ):
            return False

        # A* uses the inflated map, not the original map.
        return not self.inflated_grid[row, col]
