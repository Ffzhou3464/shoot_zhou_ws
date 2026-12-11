#!/usr/bin/env python3
"""Publish lightweight real-car waypoint and no-go previews for RViz."""

import math
from pathlib import Path

import rclpy
import yaml
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs_py import point_cloud2
from visualization_msgs.msg import Marker, MarkerArray


WAYPOINT_PATH = Path("/ws/real_maps/real_waypoints.yaml")
FALLBACK_WAYPOINT_PATH = Path(
    "/ws/ros2_ws/install/shoot_bringup/share/shoot_bringup/config/real_waypoints.yaml"
)
POINT_FIELDS = [
    PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
    PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
    PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
]
WAYPOINTS = (
    ("start", (0.20, 0.85, 1.00, 1.00)),
    ("clue", (1.00, 0.35, 0.05, 1.00)),
    ("ring", (1.00, 0.75, 0.05, 1.00)),
    ("rotating", (0.25, 1.00, 0.25, 1.00)),
    ("moving", (0.85, 0.20, 1.00, 1.00)),
    ("finish", (1.00, 0.20, 0.20, 1.00)),
)


def corridor_x_at(waypoints, y_val):
    base_x = float(waypoints["corridor_x"])
    ring = waypoints.get("ring")
    moving = waypoints.get("moving")
    if ring is not None and moving is not None:
        delta_y = float(moving[1]) - float(ring[1])
        if abs(delta_y) >= 0.05:
            slope = max(
                -0.25,
                min(0.25, (float(moving[0]) - float(ring[0])) / delta_y),
            )
            return base_x + slope * (float(y_val) - float(ring[1]))
    return base_x


def load_waypoints():
    path = WAYPOINT_PATH if WAYPOINT_PATH.is_file() else FALLBACK_WAYPOINT_PATH
    with path.open(encoding="utf-8") as stream:
        document = yaml.safe_load(stream)
    if not isinstance(document, dict) or not isinstance(document.get("waypoints"), dict):
        raise ValueError("{} must contain a top-level waypoints mapping".format(path))
    waypoints = document["waypoints"]
    for name in ("clue", "ring", "rotating", "moving", "finish"):
        value = waypoints.get(name)
        if (
            not isinstance(value, list)
            or len(value) != 3
            or any(isinstance(item, bool) or not isinstance(item, (int, float)) for item in value)
            or not all(math.isfinite(float(item)) for item in value)
        ):
            raise ValueError("{}: waypoint {} must contain three finite numbers".format(path, name))
    start = waypoints.get("start", [0.0, 0.0, 0.0])
    if (
        not isinstance(start, list)
        or len(start) != 3
        or any(isinstance(item, bool) or not isinstance(item, (int, float)) for item in start)
        or not all(math.isfinite(float(item)) for item in start)
    ):
        raise ValueError("{}: waypoint start must contain three finite numbers".format(path))
    if "corridor_x" not in waypoints or not math.isfinite(float(waypoints["corridor_x"])):
        raise ValueError("{}: waypoint corridor_x must be finite".format(path))
    return path, waypoints


def build_no_go_points(waypoints):
    ring = waypoints["ring"]
    rotating = waypoints["rotating"]
    moving = waypoints["moving"]
    if "no_go_x" in waypoints and "no_go_offset" not in waypoints:
        x = float(waypoints["no_go_x"])
        return [(x + dx, -4.5 + index * 0.04, 0.20)
                for dx in (0.0, 0.04) for index in range(138)]

    ring_x, ring_y = float(ring[0]), float(ring[1])
    rotating_x, rotating_y, rotating_yaw_deg = map(float, rotating[:3])
    moving_x, moving_y = float(moving[0]), float(moving[1])
    dx, dy = moving_x - ring_x, moving_y - ring_y
    distance = math.hypot(dx, dy)
    rotating_yaw = math.radians(rotating_yaw_deg)
    if distance < 0.05:
        tangent_x, tangent_y = -math.sin(rotating_yaw), math.cos(rotating_yaw)
    else:
        tangent_x, tangent_y = dx / distance, dy / distance
    normal_x, normal_y = -tangent_y, tangent_x
    if normal_x * math.cos(rotating_yaw) + normal_y * math.sin(rotating_yaw) <= 0.0:
        normal_x, normal_y = -normal_x, -normal_y

    stations = ((ring_x, ring_y), (rotating_x, rotating_y), (moving_x, moving_y))
    normal_projection = [x * normal_x + y * normal_y for x, y in stations]
    tangent_projection = [x * tangent_x + y * tangent_y for x, y in stations]
    p_base = max(normal_projection) + float(waypoints.get("no_go_offset", 0.35))
    s_start = min(tangent_projection) - 1.2
    s_end = max(tangent_projection) + 1.2
    steps = int(math.floor((s_end - s_start) / 0.04))
    s_values = [s_start + index * 0.04 for index in range(steps + 1)]
    if s_values[-1] < s_end - 1e-9:
        s_values.append(s_end)
    return [
        (tangent_x * along + normal_x * normal_distance,
         tangent_y * along + normal_y * normal_distance,
         0.20)
        for normal_distance in (p_base, p_base + 0.04)
        for along in s_values
    ]


def build_virtual_baffle_points(waypoints):
    points = []
    for segment in waypoints.get("virtual_baffles", []) or []:
        (x1, y1), (x2, y2) = segment
        dx, dy = float(x2) - float(x1), float(y2) - float(y1)
        length = math.hypot(dx, dy)
        if length <= 1e-9:
            continue
        nx, ny = -dy / length, dx / length
        steps = int(math.floor(length / 0.04))
        along_values = [index * 0.04 for index in range(steps + 1)]
        if along_values[-1] < length - 1e-9:
            along_values.append(length)
        for offset in (-0.01, 0.01):
            for along in along_values:
                ratio = along / length
                points.append((
                    float(x1) + dx * ratio + nx * offset,
                    float(y1) + dy * ratio + ny * offset,
                    0.20,
                ))
    return points


def marker_point(x, y, z):
    point = Marker().pose.position
    point.x, point.y, point.z = float(x), float(y), float(z)
    return point


class FieldOverlayPublisher(Node):
    def __init__(self):
        super().__init__("field_overlay_publisher")
        self.waypoint_path, self.waypoints = load_waypoints()
        self.no_go_pub = self.create_publisher(PointCloud2, "/no_go_wall", 10)
        self.waypoint_pub = self.create_publisher(MarkerArray, "/planned_waypoints", 10)
        self.create_timer(1.0, self.publish_overlay)
        self.get_logger().info("Field overlay loaded waypoints from {}".format(self.waypoint_path))

    def _route_points(self):
        wp = self.waypoints
        start = tuple(float(value) for value in wp.get("start", [0.0, 0.0, 0.0]))
        clue = tuple(float(value) for value in wp["clue"])
        ring = tuple(float(value) for value in wp["ring"])
        rotating = tuple(float(value) for value in wp["rotating"])
        moving = tuple(float(value) for value in wp["moving"])
        finish = tuple(float(value) for value in wp["finish"])
        dy = clue[1] - start[1]
        escape_y = start[1] + (
            math.copysign(min(0.25, abs(dy) * 0.5), dy) if dy != 0.0 else 0.0
        )
        route_via = wp.get("route_via")
        if isinstance(route_via, dict):
            start_fallback = [(corridor_x_at(wp, escape_y), escape_y, start[2])]
            ring_rotating_fallback = [
                (corridor_x_at(wp, ring[1]), ring[1], ring[2]),
                (corridor_x_at(wp, rotating[1]), rotating[1], rotating[2]),
            ]
            rotating_moving_fallback = [
                (corridor_x_at(wp, rotating[1]), rotating[1], rotating[2]),
                (corridor_x_at(wp, moving[1]), moving[1], moving[2]),
            ]
            moving_finish_fallback = [
                (corridor_x_at(wp, moving[1]), moving[1], finish[2])
            ]
            route = [start]
            route.extend(tuple(point) for point in route_via.get("start_to_clue", start_fallback))
            route.extend((clue, ring))
            route.extend(tuple(point) for point in route_via.get("ring_to_rotating", ring_rotating_fallback))
            route.append(rotating)
            route.extend(tuple(point) for point in route_via.get("rotating_to_moving", rotating_moving_fallback))
            route.append(moving)
            route.extend(tuple(point) for point in route_via.get("moving_to_finish", moving_finish_fallback))
            route.append(finish)
            return route
        return [
            start,
            (corridor_x_at(wp, escape_y), escape_y, start[2]),
            clue,
            ring,
            (corridor_x_at(wp, ring[1]), ring[1], ring[2]),
            (corridor_x_at(wp, rotating[1]), rotating[1], rotating[2]),
            rotating,
            (corridor_x_at(wp, rotating[1]), rotating[1], rotating[2]),
            (corridor_x_at(wp, moving[1]), moving[1], moving[2]),
            moving,
            (corridor_x_at(wp, moving[1]), moving[1], moving[2]),
            finish,
        ]

    def _waypoint_markers(self, header):
        array = MarkerArray()
        wp = self.waypoints
        for index, (name, color) in enumerate(WAYPOINTS):
            x, y, yaw_deg = map(float, wp.get(name, [0.0, 0.0, 0.0]))
            yaw = math.radians(yaw_deg)
            qz, qw = math.sin(yaw * 0.5), math.cos(yaw * 0.5)

            body = Marker()
            body.header = header
            body.ns, body.id, body.type, body.action = "waypoint_points", index, Marker.CYLINDER, Marker.ADD
            body.pose.position = marker_point(x, y, 0.10)
            body.pose.orientation.w = 1.0
            body.scale.x, body.scale.y, body.scale.z = 0.22, 0.22, 0.20
            body.color.r, body.color.g, body.color.b, body.color.a = color
            array.markers.append(body)

            arrow = Marker()
            arrow.header = header
            arrow.ns, arrow.id, arrow.type, arrow.action = "waypoint_headings", index, Marker.ARROW, Marker.ADD
            arrow.pose.position = marker_point(x, y, 0.25)
            arrow.pose.orientation.z, arrow.pose.orientation.w = qz, qw
            arrow.scale.x, arrow.scale.y, arrow.scale.z = 0.32, 0.045, 0.06
            arrow.color.r, arrow.color.g, arrow.color.b, arrow.color.a = color
            array.markers.append(arrow)

            label = Marker()
            label.header = header
            label.ns, label.id, label.type, label.action = "waypoint_labels", index, Marker.TEXT_VIEW_FACING, Marker.ADD
            label.pose.position = marker_point(x, y, 0.48)
            label.pose.orientation.w = 1.0
            label.scale.z = 0.13
            label.color.r, label.color.g, label.color.b, label.color.a = 0.1, 0.1, 0.1, 1.0
            label.text = "{} ({:.2f}, {:.2f}, {:.1f}°)".format(name, x, y, yaw_deg)
            array.markers.append(label)

        line = Marker()
        line.header = header
        line.ns, line.id, line.type, line.action = "planned_route", 0, Marker.LINE_STRIP, Marker.ADD
        line.pose.orientation.w = 1.0
        line.scale.x = 0.045
        line.color.r, line.color.g, line.color.b, line.color.a = 0.0, 0.85, 1.0, 0.95
        line.points = [marker_point(x, y, 0.04) for x, y, _ in self._route_points()]
        array.markers.append(line)
        return array

    def publish_overlay(self):
        cloud = PointCloud2()
        header = cloud.header
        header.stamp = self.get_clock().now().to_msg()
        header.frame_id = "map"
        wall_points = build_no_go_points(self.waypoints)
        wall_points.extend(build_virtual_baffle_points(self.waypoints))
        self.no_go_pub.publish(point_cloud2.create_cloud(header, POINT_FIELDS, wall_points))
        self.waypoint_pub.publish(self._waypoint_markers(header))


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = FieldOverlayPublisher()
        node.publish_overlay()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
