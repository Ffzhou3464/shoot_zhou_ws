#!/usr/bin/env python3
"""Generate the ROS 2 occupancy grid for the 3.6 m Gazebo competition arena."""

import argparse
from pathlib import Path


WIDTH = 240
HEIGHT = 240
RESOLUTION = 0.02
ORIGIN_X = -2.4
ORIGIN_Y = -2.4


def draw_rect(pixels, x_min, y_min, x_max, y_max):
    for row in range(HEIGHT):
        y = ORIGIN_Y + (HEIGHT - row - 0.5) * RESOLUTION
        if y < y_min or y >= y_max:
            continue
        row_offset = row * WIDTH
        for column in range(WIDTH):
            x = ORIGIN_X + (column + 0.5) * RESOLUTION
            if x_min <= x < x_max:
                pixels[row_offset + column] = 0


def build_map():
    pixels = bytearray([255]) * (WIDTH * HEIGHT)

    # Keep the planner inside the fence perimeter instead of routing outside it.
    for row in range(HEIGHT):
        y = ORIGIN_Y + (HEIGHT - row - 0.5) * RESOLUTION
        row_offset = row * WIDTH
        for column in range(WIDTH):
            x = ORIGIN_X + (column + 0.5) * RESOLUTION
            if not (-1.78 <= x < 1.78 and -1.78 <= y < 1.78) or y < -0.10:
                pixels[row_offset + column] = 0

    for center_x in (-0.60, 0.55):
        draw_rect(pixels, center_x - 0.0225, -0.10, center_x + 0.0225, 1.10)

    return pixels


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    pixels = build_map()
    args.output.write_bytes(
        "P5\n{} {}\n255\n".format(WIDTH, HEIGHT).encode("ascii") + pixels
    )
    print(
        "Generated {}x{} occupancy grid at {:.3f} m resolution ({} occupied cells)".format(
            WIDTH,
            HEIGHT,
            RESOLUTION,
            sum(value == 0 for value in pixels),
        )
    )


if __name__ == "__main__":
    main()
