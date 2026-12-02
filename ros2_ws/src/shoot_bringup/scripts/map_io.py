"""Read the PGM and YAML occupancy maps used by the Jazzy overlay."""

import ast
import re
from pathlib import Path


def read_pgm(path):
    data = Path(path).read_bytes()
    index = 0

    def token():
        nonlocal index
        while index < len(data):
            if data[index] in b" \t\r\n":
                index += 1
            elif data[index] == ord("#"):
                while index < len(data) and data[index] not in b"\r\n":
                    index += 1
            else:
                break
        start = index
        while index < len(data) and data[index] not in b" \t\r\n":
            index += 1
        return data[start:index]

    if token() != b"P5":
        raise ValueError("Map must be a binary PGM (P5): {}".format(path))
    width = int(token())
    height = int(token())
    max_value = int(token())
    if width <= 0 or height <= 0:
        raise ValueError("Map dimensions must be positive")
    if max_value != 255:
        raise ValueError("Only 8-bit PGM maps are supported")
    if index >= len(data) or data[index] not in b" \t\r\n":
        raise ValueError("Malformed PGM header")
    index += 2 if data[index:index + 2] == b"\r\n" else 1
    pixels = data[index:]
    if len(pixels) != width * height:
        raise ValueError(
            "PGM pixel data size mismatch: expected {}, got {}".format(width * height, len(pixels))
        )
    return width, height, pixels


def parse_map_yaml(path):
    yaml_path = Path(path).resolve()
    values = {}
    for line in yaml_path.read_text(encoding="utf-8").splitlines():
        match = re.match(r"^\s*([A-Za-z_]+)\s*:\s*(.*?)\s*$", line)
        if match:
            values[match.group(1)] = match.group(2)
    resolution = float(values["resolution"])
    origin = ast.literal_eval(values["origin"])
    occupied_threshold = float(values.get("occupied_thresh", "0.65"))
    negate = int(values.get("negate", "0"))
    image = values["image"].strip().strip("\"'")
    if not image:
        raise ValueError("Map YAML has an empty image path")
    if resolution <= 0:
        raise ValueError("Map resolution must be positive")
    if len(origin) != 3 or abs(float(origin[2])) > 1e-9:
        raise ValueError("The map reader supports a zero-yaw map origin")
    return resolution, float(origin[0]), float(origin[1]), occupied_threshold, negate, yaml_path.parent / image
