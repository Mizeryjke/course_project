import math

import numpy as np

FREE = 0
OCCUPIED = 100
UNKNOWN = -1
OCCUPIED_THRESHOLD = 50


class GridMap:

    def __init__(self, data, resolution, origin_x=0.0, origin_y=0.0):
        array = np.asarray(data, dtype=np.int16)
        if array.ndim != 2:
            raise ValueError("grid data must be 2D")
        if resolution <= 0:
            raise ValueError("resolution must be positive")
        self.data = array
        self.resolution = float(resolution)
        self.origin_x = float(origin_x)
        self.origin_y = float(origin_y)

    @classmethod
    def from_flat(cls, flat, width, height, resolution, origin_x=0.0, origin_y=0.0):
        if len(flat) != width * height:
            raise ValueError("flat data length does not match width*height")
        return cls(np.asarray(flat).reshape(height, width), resolution, origin_x, origin_y)

    @property
    def height(self):
        return self.data.shape[0]

    @property
    def width(self):
        return self.data.shape[1]

    def world_to_cell(self, x, y):
        col = math.floor((x - self.origin_x) / self.resolution)
        row = math.floor((y - self.origin_y) / self.resolution)
        return row, col

    def cell_to_world(self, row, col):
        x = self.origin_x + (col + 0.5) * self.resolution
        y = self.origin_y + (row + 0.5) * self.resolution
        return x, y

    def in_bounds(self, row, col):
        return 0 <= row < self.height and 0 <= col < self.width

    def occupied_mask(self):
        return self.data >= OCCUPIED_THRESHOLD

    def unknown_mask(self):
        return self.data == UNKNOWN

    def expanded_to_include(self, points, padding=1.0):
        if not points:
            return self
        xs = [p[0] for p in points]
        ys = [p[1] for p in points]
        res = self.resolution
        extra_left = max(0, math.ceil((self.origin_x - (min(xs) - padding)) / res))
        extra_bottom = max(0, math.ceil((self.origin_y - (min(ys) - padding)) / res))
        right_edge = self.origin_x + self.width * res
        top_edge = self.origin_y + self.height * res
        extra_right = max(0, math.ceil((max(xs) + padding - right_edge) / res))
        extra_top = max(0, math.ceil((max(ys) + padding - top_edge) / res))
        if not (extra_left or extra_bottom or extra_right or extra_top):
            return self
        data = np.pad(self.data, ((extra_bottom, extra_top), (extra_left, extra_right)),
                      constant_values=UNKNOWN)
        return GridMap(data, res, self.origin_x - extra_left * res, self.origin_y - extra_bottom * res)

    def with_occupied_points(self, points):
        data = self.data.copy()
        for x, y in points:
            row, col = self.world_to_cell(x, y)
            if self.in_bounds(row, col):
                data[row, col] = OCCUPIED
        return GridMap(data, self.resolution, self.origin_x, self.origin_y)

    def blocked_mask(self, margin, unknown_is_blocked=False):
        mask = self.occupied_mask()
        if unknown_is_blocked:
            mask = mask | self.unknown_mask()
        return inflate(mask, margin / self.resolution)


def inflate(mask, radius_cells):
    if radius_cells < 0:
        raise ValueError("radius must not be negative")
    if radius_cells == 0:
        return mask.copy()
    reach = math.ceil(radius_cells)
    height, width = mask.shape
    padded = np.pad(mask, reach, constant_values=False)
    result = mask.copy()
    limit = (radius_cells + 1e-9) ** 2
    for d_row in range(-reach, reach + 1):
        for d_col in range(-reach, reach + 1):
            if d_row * d_row + d_col * d_col <= limit:
                result |= padded[reach + d_row:reach + d_row + height,
                                 reach + d_col:reach + d_col + width]
    return result
