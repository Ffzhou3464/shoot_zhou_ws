#!/usr/bin/env python3
"""Generate real-car waypoints aligned to the field geometry in a map."""

import argparse
import math
import shutil
from collections import deque
from pathlib import Path

import numpy as np
import yaml
from PIL import Image, ImageDraw

try:
    import cv2
except ImportError:
    cv2 = None

try:
    from scipy.ndimage import distance_transform_edt
except ImportError:
    distance_transform_edt = None


BODY_POLYGON = np.asarray(
    [[0.215, 0.15], [0.215, -0.15], [-0.135, -0.15], [-0.135, 0.15]],
    dtype=float,
)


def largest_component(mask):
    """Return the largest 4-connected free-space component."""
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


def _outer_boundary(component):
    inner = component.copy()
    inner[1:, :] &= component[:-1, :]
    inner[:-1, :] &= component[1:, :]
    inner[:, 1:] &= component[:, :-1]
    inner[:, :-1] &= component[:, 1:]
    return component & ~inner


def _weighted_median(values, weights):
    order = np.argsort(values)
    values = values[order]
    weights = weights[order]
    return float(values[np.searchsorted(np.cumsum(weights), weights.sum() * 0.5)])


def fit_wall_angle(boundary_xy, resolution):
    """Fit the near-horizontal main wall direction, limited to +/-20 degrees."""
    theta = None
    if cv2 is not None:
        x = boundary_xy[:, 0]
        y = boundary_xy[:, 1]
        pad = max(0.15, resolution * 8)
        x0, y0 = float(x.min() - pad), float(y.min() - pad)
        cols = np.rint((x - x0) / resolution).astype(np.int32)
        rows = np.rint((y.max() + pad - y) / resolution).astype(np.int32)
        edge = np.zeros((int(rows.max()) + 1, int(cols.max()) + 1), dtype=np.uint8)
        edge[rows, cols] = 255
        lines = cv2.HoughLinesP(
            edge, 1, np.pi / 3600.0, threshold=max(12, int(0.35 / resolution)),
            minLineLength=max(20, int(0.8 / resolution)), maxLineGap=max(3, int(0.12 / resolution)),
        )
        if lines is not None:
            candidates = []
            for line in lines[:, 0, :]:
                dx, dy = float(line[2] - line[0]), float(-(line[3] - line[1]))
                angle = math.atan2(dy, dx)
                if abs(angle) <= math.radians(20):
                    candidates.append((angle, math.hypot(dx, dy)))
            if candidates:
                theta = _weighted_median(
                    np.asarray([item[0] for item in candidates]),
                    np.asarray([item[1] for item in candidates]),
                )

    if theta is None:
        # NumPy RANSAC-style orientation search: parallel wall samples collapse
        # into narrow normal-coordinate bands only at their true inclination.
        candidates = np.deg2rad(np.arange(-20.0, 20.0001, 0.05))
        bin_width = max(2.0 * resolution, 0.035)
        scores = np.empty(candidates.size, dtype=float)
        projections = []
        for index, angle in enumerate(candidates):
            normal = np.asarray([-math.sin(angle), math.cos(angle)])
            projection = boundary_xy @ normal
            bins = np.floor((projection - projection.min()) / bin_width).astype(np.int32)
            counts = np.bincount(bins)
            scores[index] = np.partition(counts, -2)[-2:].sum() if counts.size >= 2 else counts.max()
            projections.append((projection, bins, counts))
        best = int(np.argmax(scores))
        angle = float(candidates[best])
        projection, bins, counts = projections[best]
        peak_bins = np.argsort(counts)[-min(8, counts.size):]
        peaks = sorted(peak_bins, key=lambda value: counts[value], reverse=True)
        peak = int(peaks[0])
        center = float(projection[bins == peak].mean())
        selected = np.abs(projection - center) <= max(2.5 * bin_width, 0.06)
        points = boundary_xy[selected]
        if len(points) >= 8:
            centered = points - points.mean(axis=0)
            _eigenvalues, eigenvectors = np.linalg.eigh(centered.T @ centered)
            refined = math.atan2(float(eigenvectors[1, -1]), float(eigenvectors[0, -1]))
            if abs(refined) <= math.radians(20):
                angle = refined
        theta = angle

    theta = max(math.radians(-20), min(math.radians(20), float(theta)))
    return theta


def _numpy_edt_1d(values):
    """Exact squared Euclidean distance transform of one finite/infinite row."""
    n = values.size
    finite = np.flatnonzero(np.isfinite(values))
    result = np.full(n, np.inf, dtype=np.float64)
    if not finite.size:
        return result
    vertices = np.empty(finite.size, dtype=np.int32)
    boundaries = np.empty(finite.size + 1, dtype=np.float64)
    k = 0
    vertices[0] = int(finite[0])
    boundaries[0] = -np.inf
    boundaries[1] = np.inf
    for q_value in finite[1:]:
        q = int(q_value)
        while True:
            v = int(vertices[k])
            crossing = ((values[q] + q * q) - (values[v] + v * v)) / (2.0 * (q - v))
            if crossing > boundaries[k] or k == 0:
                break
            k -= 1
        if crossing <= boundaries[k] and k == 0:
            vertices[0] = q
            boundaries[1] = np.inf
        else:
            k += 1
            vertices[k] = q
            boundaries[k] = crossing
            boundaries[k + 1] = np.inf
    k = 0
    for q in range(n):
        while boundaries[k + 1] < q:
            k += 1
        delta = q - int(vertices[k])
        result[q] = delta * delta + values[int(vertices[k])]
    return result


def euclidean_distance_field(free):
    if cv2 is not None:
        return cv2.distanceTransform(free.astype(np.uint8), cv2.DIST_L2, cv2.DIST_MASK_PRECISE)
    if distance_transform_edt is not None:
        return distance_transform_edt(free)
    costs = np.where(free, np.inf, 0.0).astype(np.float64)
    rows = np.vstack([_numpy_edt_1d(row) for row in costs])
    squared = np.column_stack([_numpy_edt_1d(rows[:, col]) for col in range(rows.shape[1])])
    return np.sqrt(squared)


def _close_horizontal_gaps(mask, max_gap):
    """Horizontal binary closing; the NumPy fallback fills only short gaps."""
    if cv2 is not None:
        kernel = np.ones((1, max(3, 2 * max_gap + 1)), dtype=np.uint8)
        return cv2.morphologyEx(mask.astype(np.uint8), cv2.MORPH_CLOSE, kernel) > 0
    closed = mask.copy()
    for row_index, row in enumerate(mask):
        occupied = np.flatnonzero(row)
        if occupied.size < 2:
            continue
        gaps = np.diff(occupied)
        for left, right in zip(occupied[:-1][gaps <= max_gap + 1], occupied[1:][gaps <= max_gap + 1]):
            closed[row_index, left:right + 1] = True
    return closed


def _map_pixel_centers(gray, origin_x, origin_y, origin_yaw, resolution):
    height, width = gray.shape
    rows, cols = np.indices((height, width), dtype=np.float64)
    mx = (cols + 0.5) * resolution
    my = (height - rows - 0.5) * resolution
    c, s = math.cos(origin_yaw), math.sin(origin_yaw)
    return np.column_stack((
        (origin_x + c * mx - s * my).ravel(),
        (origin_y + s * mx + c * my).ravel(),
    ))


def _to_local(points, theta):
    c, s = math.cos(theta), math.sin(theta)
    return np.column_stack((c * points[:, 0] + s * points[:, 1], -s * points[:, 0] + c * points[:, 1]))


def _to_map(points, theta):
    c, s = math.cos(theta), math.sin(theta)
    return np.column_stack((c * points[:, 0] - s * points[:, 1], s * points[:, 0] + c * points[:, 1]))


def _map_to_grid(x, y, origin_x, origin_y, origin_yaw, resolution, width, height):
    dx, dy = x - origin_x, y - origin_y
    c, s = math.cos(origin_yaw), math.sin(origin_yaw)
    mx, my = c * dx + s * dy, -s * dx + c * dy
    col = mx / resolution - 0.5
    row = height - 0.5 - my / resolution
    return col, row


def _bilinear(array, x, y):
    height, width = array.shape
    if x < 0 or y < 0 or x > width - 1 or y > height - 1:
        return 0.0
    x0, y0 = int(math.floor(x)), int(math.floor(y))
    x1, y1 = min(width - 1, x0 + 1), min(height - 1, y0 + 1)
    wx, wy = x - x0, y - y0
    return float(
        array[y0, x0] * (1 - wx) * (1 - wy)
        + array[y0, x1] * wx * (1 - wy)
        + array[y1, x0] * (1 - wx) * wy
        + array[y1, x1] * wx * wy
    )


def _nearest_sdf_safe_point(point, clearance, resolution, minimum=0.30, max_shift=0.15):
    point = np.asarray(point, dtype=float)
    if clearance(*point) >= minimum:
        return tuple(point)
    max_steps = int(math.floor(max_shift / resolution))
    offsets = np.arange(-max_steps, max_steps + 1, dtype=float) * resolution
    candidates = []
    for du in offsets:
        for dv in offsets:
            shift = math.hypot(float(du), float(dv))
            if shift > max_shift + 1e-9:
                continue
            candidate = point + np.asarray([du, dv])
            value = clearance(*candidate)
            if value >= minimum:
                candidates.append((shift, -value, candidate))
    if not candidates:
        raise ValueError(
            "route via point at ({:.2f}, {:.2f}) cannot reach {:.2f} m SDF within {:.2f} m".format(
                point[0], point[1], minimum, max_shift
            )
        )
    candidates.sort(key=lambda item: (item[0], item[1]))
    return tuple(candidates[0][2])


def _morphological_baffles(local_occ, u0, vtop, resolution, bounds):
    u_min, u_max, v_min, v_max = bounds
    max_gap = max(2, int(round(0.08 / resolution)))
    closed = _close_horizontal_gaps(local_occ, max_gap)
    col_start = max(0, int(math.floor((u_min + 0.18 - u0) / resolution)))
    col_end = min(local_occ.shape[1] - 1, int(math.ceil((u_max - 0.12 - u0) / resolution)))
    target_vs = [v_max - (v_max - v_min) / 3.0, v_max - 2.0 * (v_max - v_min) / 3.0]
    bands = [
        (v_max - 0.47 * (v_max - v_min), v_max - 0.12 * (v_max - v_min)),
        (v_min + 0.12 * (v_max - v_min), v_max - 0.53 * (v_max - v_min)),
    ]
    detected = []
    for (band_low, band_high), target_v in zip(bands, target_vs):
        row_low = max(0, int(np.floor((vtop - band_high) / resolution)))
        row_high = min(closed.shape[0] - 1, int(np.ceil((vtop - band_low) / resolution)))
        if col_end <= col_start or row_high <= row_low:
            detected.append(None)
            continue
        support = closed[row_low:row_high + 1, col_start:col_end + 1].sum(axis=1)
        threshold = max(6, int((col_end - col_start + 1) * 0.025))
        rows = np.flatnonzero(support >= threshold) + row_low
        groups = []
        for row in rows:
            if not groups or row - groups[-1][-1] > 2:
                groups.append([int(row)])
            else:
                groups[-1].append(int(row))
        candidates = []
        for group in groups:
            rr, cc = np.where(closed[group, col_start:col_end + 1])
            if cc.size < max(8, int((col_end - col_start + 1) * 0.035)):
                continue
            actual_rows = np.asarray(group, dtype=float)[rr]
            actual_cols = cc + col_start
            median_v = float(np.median(vtop - (actual_rows + 0.5) * resolution))
            min_u = float(u0 + (actual_cols.min() + 0.5) * resolution)
            max_u = float(u0 + (actual_cols.max() + 0.5) * resolution)
            candidates.append((abs(median_v - target_v), median_v, min_u, max_u))
        detected.append(min(candidates, default=None, key=lambda item: item[0]))
    return detected


def _clamp(value, low, high):
    if low > high:
        raise ValueError("相邻墙/挡板间距不足 0.80 m，无法保证 0.40 m 站位净空")
    return max(low, min(high, value))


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
    if not all(math.isfinite(value) for value in (origin_x, origin_y, origin_yaw)):
        raise ValueError("map yaml origin must be finite")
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
    if not rows.size:
        raise ValueError("map contains no free connected component")

    world_centers = _map_pixel_centers(gray, origin_x, origin_y, origin_yaw, resolution)
    boundary = _outer_boundary(component).ravel()
    theta = fit_wall_angle(world_centers[boundary], resolution)
    theta_deg = math.degrees(theta)
    all_local = _to_local(world_centers, theta).reshape(height, width, 2)
    local_component = all_local[component]
    local_boundary = all_local[_outer_boundary(component)]
    u_min, v_min = np.quantile(local_component, 0.005, axis=0)
    u_max, v_max = np.quantile(local_component, 0.995, axis=0)
    if u_max - u_min < 1.0 or v_max - v_min < 1.0:
        raise ValueError("measured field bounds are too small for the 3.6 m course")

    edge_u, edge_v = local_boundary[:, 0], local_boundary[:, 1]
    walls = {
        "back_wall_u": float(np.quantile(edge_u, 0.005)),
        "front_wall_u": float(np.quantile(edge_u, 0.995)),
        "top_wall_v": float(np.quantile(edge_v, 0.995)),
        "bot_wall_v": float(np.quantile(edge_v, 0.005)),
    }
    back_u, front_u = walls["back_wall_u"], walls["front_wall_u"]
    top_v, bot_v = walls["top_wall_v"], walls["bot_wall_v"]
    span_v = top_v - bot_v
    if span_v <= 1.0:
        raise ValueError("measured field bounds are too small for baffle layout")

    occ_local = all_local[occupied]
    grid_u_min = math.floor((float(local_component[:, 0].min()) - 0.25) / resolution) * resolution
    grid_v_top = math.ceil((float(local_component[:, 1].max()) + 0.25) / resolution) * resolution
    grid_cols = int(math.ceil((float(local_component[:, 0].max()) + 0.25 - grid_u_min) / resolution)) + 1
    grid_rows = int(math.ceil((grid_v_top - (float(local_component[:, 1].min()) - 0.25)) / resolution)) + 1
    local_occ = np.zeros((grid_rows, grid_cols), dtype=bool)
    occ_cols = np.floor((occ_local[:, 0] - grid_u_min) / resolution).astype(np.int64)
    occ_rows = np.floor((grid_v_top - occ_local[:, 1]) / resolution).astype(np.int64)
    valid = (occ_rows >= 0) & (occ_rows < grid_rows) & (occ_cols >= 0) & (occ_cols < grid_cols)
    local_occ[occ_rows[valid], occ_cols[valid]] = True
    baffles = _morphological_baffles(
        local_occ, grid_u_min, grid_v_top, resolution, (back_u, front_u, bot_v, top_v)
    )
    fallback_b1 = top_v - span_v / 3.0
    fallback_b2 = top_v - 2.0 * span_v / 3.0
    b1_v = baffles[0][1] if baffles[0] is not None else fallback_b1
    b2_v = baffles[1][1] if baffles[1] is not None else fallback_b2
    baffle_min_u = min(
        (item[2] for item in baffles if item is not None), default=back_u + 0.70
    )

    # Work in local u/v coordinates. The x-axis corridor maximizes its worst
    # clearance over the full field segment between the rear wall and baffle tail.
    sdf = euclidean_distance_field(component) * resolution

    def clearance_local(u, v):
        x, y = _to_map(np.asarray([[u, v]]), theta)[0]
        col, row = _map_to_grid(x, y, origin_x, origin_y, origin_yaw, resolution, width, height)
        return _bilinear(sdf, col, row)

    def route_clearance_local(u, v):
        x, y = _to_map(np.asarray([[u, v]]), theta)[0]
        col, row = _map_to_grid(x, y, origin_x, origin_y, origin_yaw, resolution, width, height)
        return _bilinear(route_sdf, col, row)

    corridor_low = back_u + 0.25
    corridor_high = max(corridor_low, baffle_min_u - 0.02)
    corridor_candidates = np.arange(corridor_low, corridor_high + resolution * 0.5, resolution)
    v_samples = np.arange(bot_v + 0.50, top_v - 0.50 + resolution * 0.5, resolution * 2.0)
    if not corridor_candidates.size:
        corridor_candidates = np.asarray([corridor_low])
    bottlenecks = np.asarray([
        min(clearance_local(float(u), float(v)) for v in v_samples)
        for u in corridor_candidates
    ])
    best_bottleneck = float(bottlenecks.max())
    best_candidates = corridor_candidates[bottlenecks >= best_bottleneck - 1e-4]
    corridor_u = float(np.median(best_candidates))

    station_u = back_u + 1.29
    rotating_v = 0.5 * (b1_v + b2_v)
    ring_v = _clamp(rotating_v + 1.10, b1_v + 0.40, top_v - 0.40)
    moving_v = _clamp(rotating_v - 1.10, bot_v + 0.40, b2_v - 0.40)
    compartment_v = {
        "ring": (b1_v + 0.40, top_v - 0.40),
        "rotating": (b2_v + 0.40, b1_v - 0.40),
        "moving": (bot_v + 0.40, b2_v - 0.40),
    }
    local_points = {
        "start": (0.0, 0.0),
        "clue": (back_u + 0.68, max(top_v - 0.76, b1_v + 0.42)),
        "ring": (station_u, ring_v),
        "rotating": (station_u, rotating_v),
        "moving": (station_u, moving_v),
        "finish": (back_u + 0.31, bot_v + 0.27),
    }

    # Move any non-start station up the local SDF gradient, capped at 15 cm.
    adjustments = {}
    for name in ("clue", "ring", "rotating", "moving", "finish"):
        before = np.asarray(local_points[name], dtype=float)
        point = before.copy()
        initial_clearance = clearance_local(*point)
        for _ in range(8):
            if clearance_local(*point) >= 0.30:
                break
            step = resolution
            grad_u = (clearance_local(point[0] + step, point[1]) - clearance_local(point[0] - step, point[1])) / (2 * step)
            grad_v = (clearance_local(point[0], point[1] + step) - clearance_local(point[0], point[1] - step)) / (2 * step)
            norm = math.hypot(grad_u, grad_v)
            if norm < 1e-6:
                break
            remaining = 0.15 - float(np.linalg.norm(point - before))
            if remaining <= 1e-9:
                break
            candidate = point + np.asarray([grad_u, grad_v]) / norm * min(step, remaining)
            if name in compartment_v:
                candidate[1] = _clamp(candidate[1], *compartment_v[name])
            point = candidate
        local_points[name] = tuple(point)
        adjustments[name] = (initial_clearance, clearance_local(*point), float(np.linalg.norm(point - before)))

    theta_yaw = round(theta_deg, 1)
    local_waypoints = {
        "start": [0.0, 0.0, 0.0],
        "clue": [*local_points["clue"], theta_yaw + 90.0],
        "ring": [*local_points["ring"], theta_yaw],
        "rotating": [*local_points["rotating"], theta_yaw],
        "moving": [*local_points["moving"], theta_yaw],
        "finish": [*local_points["finish"], theta_yaw],
    }
    waypoints = {}
    for name, (u, v, yaw) in local_waypoints.items():
        x, y = _to_map(np.asarray([[u, v]]), theta)[0]
        waypoints[name] = [float(x), float(y), float(yaw)]
    # corridor_x is consumed by the existing launch as a map-frame scalar;
    # map the local corridor at v=0 to that scalar for compatibility.
    corridor_x, _ = _to_map(np.asarray([[corridor_u, 0.0]]), theta)[0]
    waypoints["corridor_x"] = float(corridor_x)
    waypoints["no_go_offset"] = 0.35
    virtual_baffles = []
    for idx, baffle in enumerate(baffles):
        if baffle is None:
            continue
        baffle_front_u = baffle[3]
        baffle_tail_u = max(baffle_front_u - 1.20, corridor_u + 0.35)
        if baffle_tail_u >= baffle_front_u - 0.10:
            print(
                f"警告: 挡板 {idx} 过短或紧贴走廊 (tail_u={baffle_tail_u:.2f}, front_u={baffle_front_u:.2f})，跳过生成该条 virtual_baffles"
            )
            continue
        local_ends = np.asarray([
            [baffle_tail_u, baffle[1]],
            [baffle_front_u, baffle[1]],
        ])
        virtual_baffles.append(_to_map(local_ends, theta).tolist())
    waypoints["virtual_baffles"] = virtual_baffles

    # Build the same synthetic wall geometry consumed by competition_node,
    # then include it and the published baffle rails in a route-check SDF.
    ring_local = local_points["ring"]
    rotating_local = local_points["rotating"]
    moving_local = local_points["moving"]
    lane_delta = np.asarray(moving_local) - np.asarray(ring_local)
    lane_length = float(np.linalg.norm(lane_delta))
    rotating_yaw_local = math.radians(waypoints["rotating"][2] - theta_yaw)
    if lane_length < 0.05:
        tangent = np.asarray([-math.sin(rotating_yaw_local), math.cos(rotating_yaw_local)])
    else:
        tangent = lane_delta / lane_length
    normal = np.asarray([-tangent[1], tangent[0]])
    facing = np.asarray([math.cos(rotating_yaw_local), math.sin(rotating_yaw_local)])
    if float(np.dot(normal, facing)) <= 0.0:
        normal = -normal
    stations = np.asarray([ring_local, rotating_local, moving_local], dtype=float)
    p_base = float(np.max(stations @ normal)) + float(waypoints["no_go_offset"])
    along = stations @ tangent
    s_start, s_end = float(along.min() - 1.2), float(along.max() + 1.2)
    no_go_local = []
    for offset in (0.0, 0.04):
        p = p_base + offset
        no_go_local.append((tangent * s_start + normal * p, tangent * s_end + normal * p))

    route_free = component.copy()

    def mark_local_segment(start_point, end_point):
        start_point, end_point = np.asarray(start_point), np.asarray(end_point)
        length = float(np.linalg.norm(end_point - start_point))
        samples = max(1, int(math.ceil(length / (resolution * 0.5))))
        for fraction in np.linspace(0.0, 1.0, samples + 1):
            local_xy = start_point + (end_point - start_point) * fraction
            map_xy = _to_map(np.asarray([local_xy]), theta)[0]
            col, row = _map_to_grid(
                float(map_xy[0]), float(map_xy[1]), origin_x, origin_y, origin_yaw,
                resolution, width, height,
            )
            col_index, row_index = int(round(col)), int(round(row))
            if 0 <= col_index < width and 0 <= row_index < height:
                route_free[row_index, col_index] = False

    for start_point, end_point in no_go_local:
        mark_local_segment(start_point, end_point)
    for segment in virtual_baffles:
        local_segment = _to_local(np.asarray(segment, dtype=float), theta)
        dx, dy = local_segment[1] - local_segment[0]
        length = float(math.hypot(dx, dy))
        if length <= 1e-9:
            continue
        baffle_normal = np.asarray([-dy / length, dx / length])
        for offset in (-0.01, 0.01):
            shift = baffle_normal * offset
            mark_local_segment(local_segment[0] + shift, local_segment[1] + shift)
    route_sdf = euclidean_distance_field(route_free) * resolution

    dy = local_points["clue"][1] - local_points["start"][1]
    escape_v = local_points["start"][1] + (
        math.copysign(min(0.25, abs(dy) * 0.5), dy) if dy != 0.0 else 0.0
    )
    via_local = {
        "start_to_clue": [
            _nearest_sdf_safe_point((corridor_u, escape_v), route_clearance_local, resolution)
        ],
        "ring_to_rotating": [
            _nearest_sdf_safe_point((corridor_u, ring_local[1]), route_clearance_local, resolution),
            _nearest_sdf_safe_point((corridor_u, rotating_local[1]), route_clearance_local, resolution),
        ],
        "rotating_to_moving": [
            _nearest_sdf_safe_point((corridor_u, rotating_local[1]), route_clearance_local, resolution),
            _nearest_sdf_safe_point((corridor_u, moving_local[1]), route_clearance_local, resolution),
        ],
    }

    def map_route_pose(local_point, yaw):
        x, y = _to_map(np.asarray([local_point], dtype=float), theta)[0]
        return [float(x), float(y), float(yaw)]

    waypoints["route_via"] = {
        "start_to_clue": [map_route_pose(via_local["start_to_clue"][0], waypoints["start"][2])],
        "ring_to_rotating": [
            map_route_pose(point, waypoints["rotating"][2])
            for point in via_local["ring_to_rotating"]
        ],
        "rotating_to_moving": [
            map_route_pose(point, waypoints["moving"][2])
            for point in via_local["rotating_to_moving"]
        ],
        "moving_to_finish": [],
    }
    moving_to_finish_length = float(np.linalg.norm(
        np.asarray(local_points["finish"]) - np.asarray(moving_local)
    ))
    moving_to_finish_steps = max(1, int(math.ceil(moving_to_finish_length / 0.02)))
    moving_to_finish_clearance = min(
        route_clearance_local(*(np.asarray(moving_local) +
                                (np.asarray(local_points["finish"]) - np.asarray(moving_local)) * fraction))
        for fraction in np.linspace(0.0, 1.0, moving_to_finish_steps + 1)
    )
    if moving_to_finish_clearance < 0.28:
        detour = _nearest_sdf_safe_point(
            (corridor_u, moving_local[1]), route_clearance_local, resolution, minimum=0.30
        )
        via_local["moving_to_finish"] = [detour]
        waypoints["route_via"]["moving_to_finish"] = [
            map_route_pose(detour, waypoints["finish"][2])
        ]
    else:
        via_local["moving_to_finish"] = []

    waypoints = {
        key: _round_waypoint_value(value)
        for key, value in waypoints.items()
    }

    occupied_xy = world_centers[occupied.ravel()]
    occupied_local = _to_local(occupied_xy, theta)
    checks = []
    for name in ("start", "clue", "ring", "rotating", "moving", "finish"):
        x, y, yaw = waypoints[name]
        u, v = local_points[name]
        wall_clearance = clearance_local(u, v)
        edge_margin = min(u - back_u, front_u - u, v - bot_v, top_v - v)
        body_margin = edge_margin - 0.28
        before, after, moved = adjustments.get(name, (wall_clearance, wall_clearance, 0.0))
        checks.append((name, x, y, wall_clearance, edge_margin, body_margin, before, after, moved))

    metadata = {
        "theta": theta,
        "theta_deg": theta_deg,
        "walls": walls,
        "b1_v": b1_v,
        "b2_v": b2_v,
        "b1_found": baffles[0] is not None,
        "b2_found": baffles[1] is not None,
        "baffle_min_u": baffle_min_u,
        "corridor_u": corridor_u,
        "local_points": local_points,
        "adjustments": adjustments,
        "origin": (origin_x, origin_y, origin_yaw),
        "resolution": resolution,
        "gray": gray,
        "component": component,
        "world_centers": world_centers.reshape(height, width, 2),
        "occupied_local": occupied_local,
        "route_via_local": via_local,
        "route_via_clearances": {
            "start_to_clue": [route_clearance_local(*point) for point in via_local["start_to_clue"]],
            "ring_to_rotating": [route_clearance_local(*point) for point in via_local["ring_to_rotating"]],
            "rotating_to_moving": [route_clearance_local(*point) for point in via_local["rotating_to_moving"]],
            "moving_to_finish": [route_clearance_local(*point) for point in via_local["moving_to_finish"]],
        },
        "route_via_min_direct_clearance": moving_to_finish_clearance,
    }
    return waypoints, checks, metadata


def format_yaml(waypoints):
    route_via_lines = ["  # Nav2 中继点；map 坐标 [x, y, yaw_deg]，空列表表示直达。", "  route_via:"]
    for stage in ("start_to_clue", "ring_to_rotating", "rotating_to_moving", "moving_to_finish"):
        poses = waypoints["route_via"].get(stage, [])
        if not poses:
            route_via_lines.append("    {}: []".format(stage))
        else:
            route_via_lines.append("    {}:".format(stage))
            route_via_lines.extend(
                "      - [{:.2f}, {:.2f}, {:.2f}]".format(*pose) for pose in poses
            )
    return "\n".join([
        "# 根据 field_map.yaml 自动生成的实车站位；地图或围挡变化后重新运行 auto-waypoints。",
        "# 坐标位于 map 坐标系，位置单位为米，yaw 单位为度。",
        "waypoints:",
        "  # 起跑点（保留比赛起点）",
        "  start: [{:.2f}, {:.2f}, {:.2f}]".format(*waypoints["start"]),
        "  # 局部场地内全段瓶颈净空最大的走廊中心线 X",
        "  corridor_x: {:.2f}".format(waypoints["corridor_x"]),
        "  # 线索墙前识别点",
        "  clue: [{:.2f}, {:.2f}, {:.2f}]".format(*waypoints["clue"]),
        "  # 环靶和移动靶按距旋转靶 1.10 m 锚点定位，并限制在各自安全隔间",
        "  ring: [{:.2f}, {:.2f}, {:.2f}]".format(*waypoints["ring"]),
        "  rotating: [{:.2f}, {:.2f}, {:.2f}]".format(*waypoints["rotating"]),
        "  moving: [{:.2f}, {:.2f}, {:.2f}]".format(*waypoints["moving"]),
        "  # 终点框内站位",
        "  finish: [{:.2f}, {:.2f}, {:.2f}]".format(*waypoints["finish"]),
        "  # 靶位前方禁行墙间距",
        "  no_go_offset: {:.2f}".format(waypoints["no_go_offset"]),
        "  # 根据实测挡板延伸的 map 坐标虚拟线段",
        "  virtual_baffles:",
        *([
            "    - [[{:.2f}, {:.2f}], [{:.2f}, {:.2f}]]".format(
                segment[0][0], segment[0][1], segment[1][0], segment[1][1]
            )
            for segment in waypoints["virtual_baffles"]
        ] or ["    []"]),
        *route_via_lines,
        "",
    ])


def _round_waypoint_value(value):
    if isinstance(value, dict):
        return {key: _round_waypoint_value(item) for key, item in value.items()}
    if isinstance(value, list):
        return [_round_waypoint_value(item) for item in value]
    return round(float(value), 2)


def _draw_preview(path, metadata, waypoints):
    gray = metadata["gray"]
    image = Image.fromarray(gray).convert("RGB")
    draw = ImageDraw.Draw(image)
    height, width = gray.shape
    origin_x, origin_y, origin_yaw = metadata["origin"]
    resolution = metadata["resolution"]
    theta = metadata["theta"]

    def pixel(local_u, local_v):
        x, y = _to_map(np.asarray([[local_u, local_v]]), theta)[0]
        col, row = _map_to_grid(x, y, origin_x, origin_y, origin_yaw, resolution, width, height)
        return int(round(col)), int(round(row))

    # Corridor centerline in cyan, mapped from the local field coordinates.
    corridor_u = metadata["corridor_u"]
    top_v, bot_v = metadata["walls"]["top_wall_v"], metadata["walls"]["bot_wall_v"]
    draw.line([pixel(corridor_u, bot_v), pixel(corridor_u, top_v)], fill=(0, 220, 255), width=2)

    # The no-go wall follows the rotating/moving lane tangent and sits ahead of
    # the furthest target projection, with the requested 0.35 m offset.
    ring = metadata["local_points"]["ring"]
    moving = metadata["local_points"]["moving"]
    tangent = np.asarray([moving[0] - ring[0], moving[1] - ring[1]], dtype=float)
    tangent /= np.linalg.norm(tangent)
    normal = np.asarray([-tangent[1], tangent[0]])
    if float(np.dot(normal, np.asarray([1.0, 0.0]))) < 0:
        normal = -normal
    lane = np.asarray([metadata["local_points"][key] for key in ("ring", "rotating", "moving")])
    s_values = lane @ tangent
    p_max = float(np.max(lane @ normal))
    s_low, s_high = float(s_values.min() - 1.2), float(s_values.max() + 1.2)
    for offset in (0.35, 0.39):
        p = p_max + offset
        a = normal * p + tangent * s_low
        b = normal * p + tangent * s_high
        draw.line([pixel(*a), pixel(*b)], fill=(255, 0, 200), width=2)

    def map_pixel(x, y):
        col, row = _map_to_grid(x, y, origin_x, origin_y, origin_yaw, resolution, width, height)
        return int(round(col)), int(round(row))

    route_via = waypoints.get("route_via")
    if isinstance(route_via, dict):
        start = tuple(waypoints["start"])
        clue = tuple(waypoints["clue"])
        ring = tuple(waypoints["ring"])
        rotating = tuple(waypoints["rotating"])
        moving = tuple(waypoints["moving"])
        finish = tuple(waypoints["finish"])
        local_points = metadata["local_points"]
        dy = local_points["clue"][1] - local_points["start"][1]
        escape_v = local_points["start"][1] + (
            math.copysign(min(0.25, abs(dy) * 0.5), dy) if dy != 0.0 else 0.0
        )
        escape_xy = _to_map(np.asarray([[metadata["corridor_u"], escape_v]]), theta)[0]
        ring_rotating_fallback = [
            _to_map(np.asarray([[metadata["corridor_u"], local_points[key][1]]]), theta)[0]
            for key in ("ring", "rotating")
        ]
        rotating_moving_fallback = [
            _to_map(np.asarray([[metadata["corridor_u"], local_points[key][1]]]), theta)[0]
            for key in ("rotating", "moving")
        ]
        moving_finish_fallback = [
            _to_map(np.asarray([[metadata["corridor_u"], local_points["moving"][1]]]), theta)[0]
        ]
        route = [start[:2]]
        route.extend([pose[:2] for pose in route_via.get(
            "start_to_clue", [[float(escape_xy[0]), float(escape_xy[1]), start[2]]]
        )])
        route.extend([clue[:2], ring[:2]])
        route.extend([pose[:2] for pose in route_via.get(
            "ring_to_rotating", [[float(x), float(y), rotating[2]] for x, y in ring_rotating_fallback]
        )])
        route.append(rotating[:2])
        route.extend([pose[:2] for pose in route_via.get(
            "rotating_to_moving", [[float(x), float(y), moving[2]] for x, y in rotating_moving_fallback]
        )])
        route.append(moving[:2])
        route.extend([pose[:2] for pose in route_via.get(
            "moving_to_finish", [[float(x), float(y), finish[2]] for x, y in moving_finish_fallback]
        )])
        route.append(finish[:2])
        draw.line([map_pixel(x, y) for x, y in route], fill=(0, 220, 255), width=4)

    for segment in waypoints.get("virtual_baffles", []):
        (x1, y1), (x2, y2) = segment
        dx, dy = x2 - x1, y2 - y1
        length = math.hypot(dx, dy)
        dash_length, gap_length = 0.10, 0.06
        position = 0.0
        while position < length:
            end = min(position + dash_length, length)
            p1 = (x1 + dx * position / length, y1 + dy * position / length)
            p2 = (x1 + dx * end / length, y1 + dy * end / length)
            draw.line([map_pixel(*p1), map_pixel(*p2)], fill=(255, 0, 200), width=2)
            position += dash_length + gap_length

    colors = {
        "start": (255, 255, 0), "clue": (0, 255, 100), "ring": (255, 160, 0),
        "rotating": (255, 80, 80), "moving": (80, 160, 255), "finish": (75, 0, 130),
    }
    for name in colors:
        u, v = metadata["local_points"][name]
        center = np.asarray([u, v])
        local_yaw = math.radians(waypoints[name][2] - math.degrees(theta))
        c, s = math.cos(local_yaw), math.sin(local_yaw)
        rotation = np.asarray([[c, -s], [s, c]])
        polygon = (BODY_POLYGON @ rotation.T) + center
        draw.polygon([pixel(float(point[0]), float(point[1])) for point in polygon], outline=colors[name], width=2)
        cx, cy = pixel(u, v)
        draw.ellipse((cx - 4, cy - 4, cx + 4, cy + 4), fill=colors[name])
        draw.text((cx + 5, cy + 3), name, fill=colors[name])
    image.save(path)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--map-yaml", default="real_maps/field_map.yaml")
    parser.add_argument("--output", default="real_maps/real_waypoints.yaml")
    parser.add_argument("--dry-run", action="store_true")
    parser.add_argument("--no-preview", action="store_true")
    args = parser.parse_args()
    waypoints, checks, metadata = generate(args.map_yaml)
    print("场地局部坐标主墙倾角：theta={:.2f}°（限幅 ±20°）".format(metadata["theta_deg"]))
    print(
        "局部墙线中位数（m）：back={back_wall_u:.2f}, front={front_wall_u:.2f}, "
        "top={top_wall_v:.2f}, bottom={bot_wall_v:.2f}".format(**metadata["walls"])
    )
    print(
        "挡板：Baffle1 v={:.2f}m ({}), Baffle2 v={:.2f}m ({}), 尾端最小 u={:.2f}m".format(
            metadata["b1_v"], "检测+闭运算" if metadata["b1_found"] else "三等分兜底",
            metadata["b2_v"], "检测+闭运算" if metadata["b2_found"] else "三等分兜底",
            metadata["baffle_min_u"],
        )
    )
    print("走廊：u={:.2f}m（整段最小净空最大）".format(metadata["corridor_u"]))
    print("路线中继点 SDF（m）：{}；moving_to_finish 直线最小净空={:.2f}m".format(
        ", ".join(
            "{}={}".format(stage, "/".join("{:.2f}".format(value) for value in values) or "直达")
            for stage, values in metadata["route_via_clearances"].items()
        ),
        metadata["route_via_min_direct_clearance"],
    ))
    print("站位体检（SDF 中心净空；轮廓边距为距四面外墙的最小值）：")
    print("  {:<9} {:>7} {:>7} {:>9} {:>9} {:>9} {:>9}".format("站位", "x", "y", "微调前", "微调后", "墙边距", "扣车体"))
    for name, x, y, clearance, edge, body, before, after, moved in checks:
        print("  {:<9} {:>7.2f} {:>7.2f} {:>8.2f}m {:>8.2f}m {:>8.2f}m {:>8.2f}m{}".format(
            name, x, y, before, after, edge, body,
            "（微调 {:.2f}m）".format(moved) if moved > 0.005 else "",
        ))
        if name != "start" and after < 0.30:
            print("    警告：{} 在 15 cm 微调范围内仍未达到 0.30 m SDF。".format(name))
    content = format_yaml(waypoints)
    print("生成点位 YAML：")
    print(content, end="")
    if args.dry_run:
        print("DRY_RUN: 未写入点位或预览文件")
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
    if not args.no_preview:
        preview = output.with_name("waypoints_preview.png")
        _draw_preview(preview, metadata, waypoints)
        print("已写入预览图：{}".format(preview))


if __name__ == "__main__":
    main()
