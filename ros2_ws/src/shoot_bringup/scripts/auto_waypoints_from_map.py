#!/usr/bin/env python3
"""Generate real-car station waypoints from an axis-aligned occupancy map."""

import argparse
import math
import shutil
from collections import deque
from pathlib import Path

import numpy as np
import yaml
from PIL import Image


def largest_component(mask):
    height, width = mask.shape
    flat_mask = mask.ravel()
    visited = np.zeros(flat_mask.size, dtype=bool)
    largest = []
    for start in np.flatnonzero(flat_mask):
        start = int(start)
        if visited[start]:
            continue
        visited[start] = True
        queue = deque([start])
        component = []
        while queue:
            index = queue.popleft()
            component.append(index)
            row, col = divmod(index, width)
            for neighbor in (
                index - 1 if col else -1,
                index + 1 if col + 1 < width else -1,
                index - width if row else -1,
                index + width if row + 1 < height else -1,
            ):
                if neighbor >= 0 and flat_mask[neighbor] and not visited[neighbor]:
                    visited[neighbor] = True
                    queue.append(neighbor)
        if len(component) > len(largest):
            largest = component
    result = np.zeros(mask.shape, dtype=bool)
    result.ravel()[largest] = True
    return result


def nearest_wall_samples(
    component, occupied, axis, low, high, side, coordinate_origin, resolution, height
):
    samples = []
    rows, cols = component.shape
    if axis == "x":
        first = max(0, int(math.ceil(low)))
        last = min(rows - 1, int(math.floor(high)))
        for row in range(first, last + 1):
            free_cols = np.flatnonzero(component[row])
            if not len(free_cols):
                continue
            edge = int(free_cols[0] if side == "min" else free_cols[-1])
            candidates = range(edge - 1, max(-1, edge - 9), -1) if side == "min" else range(edge + 1, min(cols, edge + 9))
            wall_cols = [col for col in candidates if occupied[row, col]]
            if wall_cols:
                col = max(wall_cols) if side == "min" else min(wall_cols)
                samples.append(coordinate_origin + (col + 0.5) * resolution)
    else:
        first = max(0, int(math.ceil(low)))
        last = min(cols - 1, int(math.floor(high)))
        for col in range(first, last + 1):
            free_rows = np.flatnonzero(component[:, col])
            if not len(free_rows):
                continue
            edge = int(free_rows[0] if side == "min" else free_rows[-1])
            candidates = range(edge - 1, max(-1, edge - 9), -1) if side == "min" else range(edge + 1, min(rows, edge + 9))
            wall_rows = [row for row in candidates if occupied[row, col]]
            if wall_rows:
                row = max(wall_rows) if side == "min" else min(wall_rows)
                samples.append(coordinate_origin + (height - row - 0.5) * resolution)
    return samples


def horizontal_baffle(component, occupied, target_row, band_low, band_high):
    height, width = component.shape
    row_min, row_max = np.flatnonzero(component.any(axis=1))[[0, -1]]
    col_min, col_max = np.flatnonzero(component.any(axis=0))[[0, -1]]
    col_start = int(col_min) + 4
    col_end = int(col_max) - 3
    row_start = max(int(row_min) + 2, int(math.floor(band_low)))
    row_end = min(int(row_max) - 2, int(math.ceil(band_high)))
    threshold = max(5, int((col_end - col_start + 1) * 0.025))
    candidate_rows = [
        row
        for row in range(row_start, row_end + 1)
        if int(np.count_nonzero(occupied[row, col_start : col_end + 1])) >= threshold
    ]
    groups = []
    for row in candidate_rows:
        if not groups or row - groups[-1][-1] > 2:
            groups.append([row])
        else:
            groups[-1].append(row)
    candidates = []
    min_pixels = max(8, int((col_end - col_start + 1) * 0.04))
    min_span = max(6, int((col_end - col_start + 1) * 0.03))
    for group in groups:
        rr, cc = np.where(occupied[group, col_start : col_end + 1])
        if len(cc) < min_pixels or int(cc.max() - cc.min() + 1) < min_span:
            continue
        absolute_rows = np.asarray(group, dtype=float)[rr]
        absolute_cols = cc + col_start
        candidates.append((abs(float(np.median(absolute_rows)) - target_row), absolute_rows, absolute_cols))
    if not candidates:
        return None
    _distance, rows, cols = min(candidates, key=lambda item: item[0])
    return rows, cols


def generate(map_yaml):
    map_yaml = Path(map_yaml).resolve()
    config = yaml.safe_load(map_yaml.read_text(encoding="utf-8"))
    if not isinstance(config, dict):
        raise ValueError("map yaml must contain a mapping")
    resolution = float(config["resolution"])
    origin = config["origin"]
    if resolution <= 0.0 or not math.isfinite(resolution) or len(origin) < 3:
        raise ValueError("map yaml has an invalid resolution or origin")
    origin_x, origin_y, origin_yaw = map(float, origin[:3])
    if not math.isfinite(origin_yaw) or abs(origin_yaw) > 1e-6:
        raise ValueError("waypoint generation requires an axis-aligned map origin (yaw=0)")
    image_path = Path(config["image"])
    if not image_path.is_absolute():
        image_path = map_yaml.parent / image_path
    with Image.open(image_path) as image:
        gray = np.asarray(image.convert("L"), dtype=np.uint8)
    height, width = gray.shape
    negate = int(config.get("negate", 0))
    free_thresh = float(config.get("free_thresh", 0.196))
    occupied_thresh = float(config.get("occupied_thresh", 0.65))
    intensity = gray.astype(np.float32) / 255.0
    occupancy = intensity if negate else 1.0 - intensity
    free = occupancy < free_thresh
    occupied = occupancy > occupied_thresh
    component = largest_component(free)
    rows, cols = np.where(component)
    if not len(rows):
        raise ValueError("map contains no free connected component")
    row_min, row_max = int(rows.min()), int(rows.max())
    col_min, col_max = int(cols.min()), int(cols.max())
    row_span = row_max - row_min
    col_span = col_max - col_min
    # Ignore corner rounding and isolated map speckles when measuring walls.
    row_inner_low = row_min + row_span * 0.12
    row_inner_high = row_max - row_span * 0.12
    col_inner_low = col_min + col_span * 0.12
    col_inner_high = col_max - col_span * 0.12
    walls = {
        "back_wall_x": nearest_wall_samples(
            component, occupied, "x", row_inner_low, row_inner_high, "min", origin_x, resolution, height
        ),
        "front_wall_x": nearest_wall_samples(
            component, occupied, "x", row_inner_low, row_inner_high, "max", origin_x, resolution, height
        ),
        "top_wall_y": nearest_wall_samples(
            component, occupied, "y", col_inner_low, col_inner_high, "min", origin_y, resolution, height
        ),
        "bot_wall_y": nearest_wall_samples(
            component, occupied, "y", col_inner_low, col_inner_high, "max", origin_y, resolution, height
        ),
    }
    wall_values = {name: float(np.median(values)) for name, values in walls.items() if values}
    if len(wall_values) != 4:
        raise ValueError("could not robustly measure all four occupied wall boundaries")
    back_x = wall_values["back_wall_x"]
    front_x = wall_values["front_wall_x"]
    top_y = wall_values["top_wall_y"]
    bot_y = wall_values["bot_wall_y"]
    y_span = top_y - bot_y
    if y_span <= 1.0 or front_x - back_x <= 1.0:
        raise ValueError("measured field bounds are too small for the 3.6 m course")

    b1_target = row_min + row_span / 3.0
    b2_target = row_min + 2.0 * row_span / 3.0
    b1 = horizontal_baffle(component, occupied, b1_target, row_min + 0.12 * row_span, row_min + 0.50 * row_span)
    b2 = horizontal_baffle(component, occupied, b2_target, row_min + 0.50 * row_span, row_max - 0.12 * row_span)

    def world_y(pixel_rows):
        return origin_y + (height - np.asarray(pixel_rows, dtype=float) - 0.5) * resolution

    def world_x(pixel_cols):
        return origin_x + (np.asarray(pixel_cols, dtype=float) + 0.5) * resolution

    b1_y = float(np.median(world_y(b1[0]))) if b1 is not None else top_y - y_span / 3.0
    b2_y = float(np.median(world_y(b2[0]))) if b2 is not None else top_y - 2.0 * y_span / 3.0
    baffle_cols = [b[1] for b in (b1, b2) if b is not None]
    baffle_min_x = (
        float(min(float(np.min(world_x(values))) for values in baffle_cols))
        if baffle_cols
        else back_x + 0.70
    )
    contour = {
        "left": origin_x + (col_min + 0.5) * resolution,
        "right": origin_x + (col_max + 0.5) * resolution,
        "top": origin_y + (height - row_min - 0.5) * resolution,
        "bottom": origin_y + (height - row_max - 0.5) * resolution,
    }

    corridor_x = max((back_x + baffle_min_x) / 2.0, back_x + 0.39)
    station_x = back_x + 1.29
    waypoints = {
        "start": [0.00, 0.00, 0.0],
        "corridor_x": corridor_x,
        "clue": [back_x + 0.68, max(top_y - 0.76, b1_y + 0.42), 90.0],
        "ring": [station_x, (top_y + b1_y) / 2.0, 0.0],
        "rotating": [station_x, (b1_y + b2_y) / 2.0, 0.0],
        "moving": [station_x, (b2_y + bot_y) / 2.0, 0.0],
        "finish": [back_x + 0.31, bot_y + 0.27, 0.0],
        "no_go_offset": 0.35,
    }
    waypoints = {
        key: ([round(float(v), 2) for v in value] if isinstance(value, list) else round(float(value), 2))
        for key, value in waypoints.items()
    }

    occupied_rows, occupied_cols = np.where(occupied)
    occupied_x = world_x(occupied_cols)
    occupied_y = world_y(occupied_rows)
    checks = []
    for name in ("start", "clue", "ring", "rotating", "moving", "finish"):
        x, y, _yaw = waypoints[name]
        nearest = float(np.hypot(occupied_x - x, occupied_y - y).min()) if len(occupied_x) else float("inf")
        edge = min(
            x - contour["left"], contour["right"] - x,
            y - contour["bottom"], contour["top"] - y,
        )
        checks.append((name, x, y, nearest, edge, edge - 0.28))
    return wall_values, b1_y, b2_y, baffle_min_x, b1 is not None, b2 is not None, waypoints, checks


def format_yaml(waypoints):
    return "\n".join(
        [
            "# 根据 field_map.yaml 自动生成的实车站位；地图或围挡变化后重新运行 auto-waypoints。",
            "# 位置单位为米，yaw 单位为度；坐标位于 map 坐标系。",
            "waypoints:",
            "  # 起跑点（保留比赛起点）",
            "  start: [{:.2f}, {:.2f}, {:.2f}]".format(*waypoints["start"]),
            "  # 由后墙与挡板尾端计算的安全走廊 X",
            "  corridor_x: {:.2f}".format(waypoints["corridor_x"]),
            "  # 线索墙前识别点，远离上侧挡板膨胀区",
            "  clue: [{:.2f}, {:.2f}, {:.2f}]".format(*waypoints["clue"]),
            "  # 环靶、旋转靶、移动靶站位",
            "  ring: [{:.2f}, {:.2f}, {:.2f}]".format(*waypoints["ring"]),
            "  rotating: [{:.2f}, {:.2f}, {:.2f}]".format(*waypoints["rotating"]),
            "  moving: [{:.2f}, {:.2f}, {:.2f}]".format(*waypoints["moving"]),
            "  # 右下终点框内站位，避开墙体膨胀区",
            "  finish: [{:.2f}, {:.2f}, {:.2f}]".format(*waypoints["finish"]),
            "  # 靶位前方禁行墙与靶位投影的间距",
            "  no_go_offset: {:.2f}".format(waypoints["no_go_offset"]),
            "",
        ]
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--map-yaml", default="real_maps/field_map.yaml")
    parser.add_argument("--output", default="real_maps/real_waypoints.yaml")
    parser.add_argument("--dry-run", action="store_true")
    args = parser.parse_args()
    wall_values, b1_y, b2_y, baffle_min_x, b1_found, b2_found, waypoints, checks = generate(args.map_yaml)
    print(
        "地图墙线中位数（m）：back_wall_x={back_wall_x:.2f}, front_wall_x={front_wall_x:.2f}, "
        "top_wall_y={top_wall_y:.2f}, bot_wall_y={bot_wall_y:.2f}".format(**wall_values)
    )
    print(
        "挡板：Baffle1 y={:.2f}m ({}), Baffle2 y={:.2f}m ({}), baffle_min_x={:.2f}m".format(
            b1_y, "检测" if b1_found else "三等分兜底",
            b2_y, "检测" if b2_found else "三等分兜底", baffle_min_x,
        )
    )
    print("站位体检（中心到占用像素净空；边界余量=距最近围墙-0.28m）：")
    print("  {:<9} {:>7} {:>7} {:>12} {:>12} {:>12}".format("站位", "x", "y", "中心净空m", "轮廓边距m", "扣车体后m"))
    for name, x, y, clearance, edge, margin in checks:
        print("  {:<9} {:>7.2f} {:>7.2f} {:>12.2f} {:>12.2f} {:>12.2f}".format(name, x, y, clearance, edge, margin))
    content = format_yaml(waypoints)
    print("生成点位 YAML：")
    print(content, end="")
    if args.dry_run:
        print("DRY_RUN: 未写入文件")
        return
    output = Path(args.output).resolve()
    output.parent.mkdir(parents=True, exist_ok=True)
    if output.exists():
        backup = output.with_name("real_waypoints.yaml.bak")
        shutil.copy2(output, backup)
        print("已备份现有点位：{}".format(backup))
    temporary = output.with_name(output.name + ".tmp")
    temporary.write_text(content, encoding="utf-8", newline="\n")
    temporary.replace(output)
    print("已写入：{}".format(output))


if __name__ == "__main__":
    main()
