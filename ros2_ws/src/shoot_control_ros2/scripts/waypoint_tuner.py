#!/usr/bin/env python3
"""Loopback ROS 2 waypoint editor with a native GTK 3 host interface."""

import argparse
import copy
import json
import math
import os
import re
import shutil
import tempfile
import threading
import time
from http.server import BaseHTTPRequestHandler, HTTPServer
try:
    from http.server import ThreadingHTTPServer
except ImportError:  # Python 3.6: ThreadingHTTPServer was added in 3.7
    from socketserver import ThreadingMixIn

    class ThreadingHTTPServer(ThreadingMixIn, HTTPServer):
        daemon_threads = True
from pathlib import Path
from urllib.error import URLError
from urllib.request import Request, urlopen


DEFAULT_PORT = 18766
WAYPOINT_NAMES = ("clue", "ring", "rotating", "moving", "finish")
MAX_LINEAR_SPEED = 0.25
MAX_ANGULAR_SPEED = 0.70
HEARTBEAT_TIMEOUT = 0.30


def _finite_number(value, label):
    if isinstance(value, bool):
        raise ValueError("{} must be a finite number".format(label))
    number = float(value)
    if not math.isfinite(number):
        raise ValueError("{} must be a finite number".format(label))
    return number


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


def _load_yaml(path):
    import yaml

    data = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
    if not isinstance(data, dict):
        raise ValueError("{} must contain a YAML mapping".format(path))
    return data


def _load_map_metadata(path):
    data = _load_yaml(path)
    image = data.get("image")
    origin = data.get("origin")
    resolution = _finite_number(data.get("resolution"), "map resolution")
    if resolution <= 0.0:
        raise ValueError("Map resolution must be greater than zero")
    if not image or not isinstance(origin, (tuple, list)) or len(origin) < 3:
        raise ValueError("Map YAML needs image, resolution, and a three-value origin")
    return {
        "image": str((Path(path).parent / image).resolve()),
        "resolution": resolution,
        "origin": [_finite_number(value, "map origin") for value in origin[:3]],
    }


def _validated_waypoint_payload(payload):
    values = payload.get("waypoints")
    if not isinstance(values, dict):
        raise ValueError("waypoints must be an object")
    result = {}
    for name in WAYPOINT_NAMES:
        point = values.get(name)
        if not isinstance(point, list) or len(point) != 3:
            raise ValueError("{} must contain [x, y, yaw_deg]".format(name))
        result[name] = [
            _finite_number(value, "{}.{}".format(name, index))
            for index, value in enumerate(point)
        ]
    result["corridor_x"] = _finite_number(
        values.get("corridor_x"), "corridor_x"
    )
    return result


def _target_route_via(route_via, old_corridor_x, new_corridor_x, rotating_y, rotating_yaw, moving_y, moving_yaw):
    corridor_delta = new_corridor_x - old_corridor_x

    def target_x(name):
        points = route_via.get(name)
        if isinstance(points, list) and points and isinstance(points[-1], (list, tuple)) and points[-1]:
            old_x = float(points[-1][0])
        else:
            old_x = old_corridor_x
        return old_x + corridor_delta

    return {
        "ring_to_rotating": [[target_x("ring_to_rotating"), rotating_y, rotating_yaw]],
        "rotating_to_moving": [[target_x("rotating_to_moving"), moving_y, moving_yaw]],
    }


def _save_waypoints(path, values):
    import yaml

    path = Path(path)
    current = _load_yaml(path)
    waypoints = current.get("waypoints")
    if not isinstance(waypoints, dict):
        raise ValueError("Existing waypoint YAML has no waypoints mapping")
    route_via = waypoints.get("route_via")
    if not isinstance(route_via, dict):
        raise ValueError("Existing waypoint YAML has no route_via mapping")

    old_corridor_x = _finite_number(waypoints.get("corridor_x", values["corridor_x"]), "corridor_x")
    updated_route_via = _target_route_via(
        route_via, old_corridor_x, values["corridor_x"],
        values["rotating"][1], values["rotating"][2],
        values["moving"][1], values["moving"][2],
    )
    for name in WAYPOINT_NAMES:
        waypoints[name] = values[name]
    corridor_x = values["corridor_x"]
    waypoints["corridor_x"] = corridor_x
    route_via.update(updated_route_via)

    backup_path = path.with_name(path.name + ".bak")
    shutil.copy2(path, backup_path)
    temporary_path = None
    try:
        descriptor, temporary_name = tempfile.mkstemp(
            prefix=path.name + ".", suffix=".tmp", dir=str(path.parent)
        )
        temporary_path = Path(temporary_name)
        with os.fdopen(descriptor, "w", encoding="utf-8") as output:
            yaml.safe_dump(
                current,
                output,
                allow_unicode=True,
                sort_keys=False,
                default_flow_style=False,
            )
            output.flush()
            os.fsync(output.fileno())
        os.replace(str(temporary_path), str(path))
    finally:
        if temporary_path is not None and temporary_path.exists():
            temporary_path.unlink()
    return str(backup_path)


def run_ros_node(port, map_yaml, waypoints_yaml):
    import rclpy
    from geometry_msgs.msg import Twist
    from rclpy.duration import Duration
    from rclpy.node import Node
    from rclpy.time import Time
    from tf2_ros import Buffer, TransformException, TransformListener

    class WaypointTunerNode(Node):
        def __init__(self):
            super().__init__("waypoint_tuner")
            self.waypoints_path = Path(waypoints_yaml)
            loaded = _load_yaml(self.waypoints_path).get("waypoints")
            if not isinstance(loaded, dict):
                raise ValueError("Waypoint YAML has no waypoints mapping")
            self.waypoints = loaded
            self.map_metadata = _load_map_metadata(map_yaml)
            self.tf_buffer = Buffer()
            self.tf_listener = TransformListener(self.tf_buffer, self, spin_thread=False)
            self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
            self.state_lock = threading.Lock()
            self.save_lock = threading.Lock()
            self.command = {"vx": 0.0, "vy": 0.0, "wz": 0.0}
            self.last_heartbeat = 0.0
            self.closing = False
            self.tf_state = {
                "tf_ok": False,
                "x": None,
                "y": None,
                "yaw_deg": None,
            }
            self.server = None
            self.server_thread = None
            self.create_timer(0.05, self._tick)

        def _tick(self):
            try:
                transform = self.tf_buffer.lookup_transform(
                    "map", "base_footprint", Time(), timeout=Duration(seconds=0.0)
                )
                translation = transform.transform.translation
                rotation = transform.transform.rotation
                yaw = math.atan2(
                    2.0 * (rotation.w * rotation.z + rotation.x * rotation.y),
                    1.0 - 2.0 * (rotation.y * rotation.y + rotation.z * rotation.z),
                )
                pose = {
                    "tf_ok": True,
                    "x": float(translation.x),
                    "y": float(translation.y),
                    "yaw_deg": math.degrees(yaw),
                }
            except TransformException:
                pose = {"tf_ok": False, "x": None, "y": None, "yaw_deg": None}
            now = time.monotonic()
            with self.state_lock:
                self.tf_state = pose
                if now - self.last_heartbeat > HEARTBEAT_TIMEOUT:
                    self.command = {"vx": 0.0, "vy": 0.0, "wz": 0.0}
                command = dict(self.command)
            message = Twist()
            message.linear.x = command["vx"]
            message.linear.y = command["vy"]
            message.angular.z = command["wz"]
            self.cmd_pub.publish(message)

        def state(self):
            with self.state_lock:
                result = dict(self.tf_state)
                result["velocity"] = dict(self.command)
                result["waypoints"] = copy.deepcopy(self.waypoints)
                result["map"] = self.map_metadata
                return result

        def set_velocity(self, payload):
            values = {
                "vx": _finite_number(payload.get("vx"), "vx"),
                "vy": _finite_number(payload.get("vy"), "vy"),
                "wz": _finite_number(payload.get("wz"), "wz"),
            }
            values["vx"] = max(-MAX_LINEAR_SPEED, min(MAX_LINEAR_SPEED, values["vx"]))
            values["vy"] = max(-MAX_LINEAR_SPEED, min(MAX_LINEAR_SPEED, values["vy"]))
            values["wz"] = max(-MAX_ANGULAR_SPEED, min(MAX_ANGULAR_SPEED, values["wz"]))
            with self.state_lock:
                if self.closing:
                    raise ValueError("Waypoint tuner is shutting down")
                self.command = values
                self.last_heartbeat = time.monotonic()
            return values

        def stop_motion(self):
            with self.state_lock:
                self.command = {"vx": 0.0, "vy": 0.0, "wz": 0.0}
                self.last_heartbeat = 0.0
            self.cmd_pub.publish(Twist())

        def save(self, payload):
            values = _validated_waypoint_payload(payload)
            with self.save_lock:
                backup_path = _save_waypoints(self.waypoints_path, values)
                with self.state_lock:
                    route_via = self.waypoints["route_via"]
                    updated_route_via = _target_route_via(
                        route_via, self.waypoints["corridor_x"], values["corridor_x"],
                        values["rotating"][1], values["rotating"][2],
                        values["moving"][1], values["moving"][2],
                    )
                    for name in WAYPOINT_NAMES:
                        self.waypoints[name] = values[name]
                    self.waypoints["corridor_x"] = values["corridor_x"]
                    route_via.update(updated_route_via)
                    saved_waypoints = copy.deepcopy(self.waypoints)
            return backup_path, saved_waypoints

        def start_server(self):
            node = self

            class Handler(BaseHTTPRequestHandler):
                def _send_json(self, status, data):
                    body = json.dumps(data, ensure_ascii=False, allow_nan=False).encode("utf-8")
                    self.send_response(status)
                    self.send_header("Content-Type", "application/json; charset=utf-8")
                    self.send_header("Content-Length", str(len(body)))
                    self.end_headers()
                    self.wfile.write(body)

                def _read_json(self):
                    length = int(self.headers.get("Content-Length", "0"))
                    if length <= 0 or length > 16384:
                        raise ValueError("Invalid JSON request size")
                    payload = json.loads(self.rfile.read(length).decode("utf-8"))
                    if not isinstance(payload, dict):
                        raise ValueError("Request body must be a JSON object")
                    return payload

                def do_GET(self):
                    if self.path != "/state":
                        self._send_json(404, {"error": "not found"})
                        return
                    self._send_json(200, node.state())

                def do_POST(self):
                    try:
                        if self.path == "/stop":
                            node.stop_motion()
                            self._send_json(200, {"ok": True})
                        elif self.path == "/cmd_vel":
                            command = node.set_velocity(self._read_json())
                            self._send_json(200, {"ok": True, "velocity": command})
                        elif self.path == "/save":
                            backup_path, waypoints = node.save(self._read_json())
                            self._send_json(
                                200,
                                {"ok": True, "backup": backup_path, "waypoints": waypoints},
                            )
                        else:
                            self._send_json(404, {"error": "not found"})
                    except (ValueError, OSError, KeyError, TypeError) as error:
                        self._send_json(400, {"error": str(error)})

                def log_message(self, *_args):
                    return

            class LocalHTTPServer(ThreadingHTTPServer):
                daemon_threads = True
                allow_reuse_address = True

            self.server = LocalHTTPServer(("127.0.0.1", port), Handler)
            self.server_thread = threading.Thread(
                target=self.server.serve_forever,
                name="waypoint-tuner-http",
                daemon=True,
            )
            self.server_thread.start()

        def close(self):
            with self.state_lock:
                self.closing = True
                self.command = {"vx": 0.0, "vy": 0.0, "wz": 0.0}
                self.last_heartbeat = 0.0
            if self.server is not None:
                self.server.shutdown()
                self.server.server_close()
            if self.server_thread is not None:
                self.server_thread.join(timeout=2.0)
            self.cmd_pub.publish(Twist())

    rclpy.init()
    node = WaypointTunerNode()
    try:
        node.start_server()
        node.get_logger().info(
            "Waypoint tuner listening on http://127.0.0.1:{}/state".format(port)
        )
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def _parse_map_yaml(path):
    values = {}
    for raw_line in Path(path).read_text(encoding="utf-8").splitlines():
        line = raw_line.split("#", 1)[0].strip()
        if ":" not in line:
            continue
        key, value = (part.strip() for part in line.split(":", 1))
        if key in ("image", "resolution", "origin"):
            values[key] = value
    image = values["image"].strip("'\"")
    origin_text = values["origin"].strip().strip("[]")
    origin = [float(value.strip()) for value in origin_text.split(",")]
    if len(origin) < 3:
        raise ValueError("Map origin must contain x, y, and yaw")
    return {
        "image": str((Path(path).parent / image).resolve()),
        "resolution": float(values["resolution"]),
        "origin": origin[:3],
    }


def _read_pgm(path):
    data = Path(path).read_bytes()
    position = 0

    def token():
        nonlocal position
        while position < len(data):
            if data[position] in b" \t\r\n":
                position += 1
            elif data[position] == ord("#"):
                while position < len(data) and data[position] not in b"\r\n":
                    position += 1
            else:
                break
        start = position
        while position < len(data) and data[position] not in b" \t\r\n#":
            position += 1
        return data[start:position].decode("ascii")

    magic = token()
    width, height, maximum = int(token()), int(token()), int(token())
    if width <= 0 or height <= 0 or not 0 < maximum <= 65535:
        raise ValueError("Invalid PGM dimensions or maximum value")
    if magic == "P2":
        pixel_data = re.sub(rb"#[^\r\n]*", b"", data[position:])
        pixels = [int(value) for value in pixel_data.split()]
    elif magic == "P5":
        if position >= len(data) or data[position] not in b" \t\r\n":
            raise ValueError("PGM header has no pixel separator")
        if data[position:position + 2] == b"\r\n":
            position += 2
        else:
            position += 1
        raw = data[position:]
        if maximum < 256:
            pixels = list(raw[:width * height])
        else:
            pixels = [int.from_bytes(raw[i:i + 2], "big") for i in range(0, width * height * 2, 2)]
    else:
        raise ValueError("Only P2 and P5 PGM maps are supported")
    if len(pixels) != width * height:
        raise ValueError("PGM pixel data length does not match its dimensions")
    grayscale = bytes(max(0, min(255, round(value * 255 / maximum))) for value in pixels)
    rgb = bytearray(width * height * 3)
    rgb[0::3] = grayscale
    rgb[1::3] = grayscale
    rgb[2::3] = grayscale
    return width, height, bytes(rgb)


def run_host_ui(port, map_yaml):
    import gi
    gi.require_version("Gtk", "3.0")
    gi.require_version("Pango", "1.0")
    gi.require_version("PangoCairo", "1.0")
    from gi.repository import Gdk, GdkPixbuf, GLib, Gtk, Pango, PangoCairo
    import cairo

    map_metadata = _parse_map_yaml(map_yaml)
    map_width, map_height, map_rgb = _read_pgm(map_metadata["image"])
    rowstride = map_width * 3
    pixbuf = GdkPixbuf.Pixbuf.new_from_data(
        map_rgb,
        GdkPixbuf.Colorspace.RGB,
        False,
        8,
        map_width,
        map_height,
        rowstride,
    )
    endpoint = "http://127.0.0.1:{}".format(int(port))

    css = b"""
    window { background: #101820; color: #e6edf3; }
    label { color: #e6edf3; }
    label.tf-ok { color: #3fb950; font-weight: bold; }
    label.tf-wait { color: #f0883e; font-weight: bold; }
    label.status-ok { color: #66d9e8; }
    label.status-saved { color: #3fb950; font-weight: bold; }
    label.status-dirty { color: #f0883e; font-weight: bold; }
    label.status-err { color: #ff7b72; font-weight: bold; }
    frame { background: #18232d; border: 1px solid #354553; border-radius: 7px; padding: 4px; }
    frame > label { color: #66d9e8; font-weight: bold; }
    button { background: #263744; color: #f3f6f8; border: 1px solid #435968; border-radius: 5px; padding: 4px 6px; }
    button:hover { background: #344b5a; }
    button.stop { background: #a9363c; color: white; font-weight: bold; }
    button.save { background: #176b62; color: white; font-weight: bold; }
    entry, spinbutton { background: #17232d; color: #e6edf3; border: 1px solid #405563; padding: 2px 3px; }
    """
    provider = Gtk.CssProvider()
    provider.load_from_data(css)
    Gtk.StyleContext.add_provider_for_screen(
        Gdk.Screen.get_default(), provider, Gtk.STYLE_PROVIDER_PRIORITY_APPLICATION
    )

    class WaypointWindow(Gtk.Window):
        def __init__(self):
            super().__init__(title="Abot 地图点位标定")
            self.set_default_size(1160, 660)
            self.set_resizable(True)
            self.port = int(port)
            self.map_yaml = Path(map_yaml)
            self.state = {}
            self.fields = {}
            self.fields_initialized = False
            self._loading_fields = False
            self.dirty = False
            self.saved_notice = False
            self.pressed_keys = set()
            self.pressed_buttons = set()
            self.shift_pressed = False
            self.rotated = True
            self.last_error = "等待本机 ROS 2 服务…"
            self.last_state_request = 0.0
            self._build_ui(Gtk)
            self.add_events(Gdk.EventMask.KEY_PRESS_MASK | Gdk.EventMask.KEY_RELEASE_MASK)
            self.connect("key-press-event", self._key_press)
            self.connect("key-release-event", self._key_release)
            self.connect("focus-out-event", self._focus_out)
            self.connect("destroy", self._destroy)
            self._initialize_fields()
            GLib.timeout_add(100, self._heartbeat)

        def _request(self, method, path, payload=None):
            data = None if payload is None else json.dumps(payload).encode("utf-8")
            request = Request(
                endpoint + path,
                data=data,
                headers={"Content-Type": "application/json"},
                method=method,
            )
            with urlopen(request, timeout=0.20) as response:
                return json.loads(response.read().decode("utf-8"))

        def _build_ui(self, Gtk):
            root = Gtk.Box(orientation=Gtk.Orientation.HORIZONTAL, spacing=8)
            root.set_border_width(8)
            self.add(root)
            self.canvas = Gtk.DrawingArea()
            self.canvas.set_size_request(520, 460)
            # 允许画布持有焦点并接收点击：点地图即可把焦点从右侧 SpinButton 抢回来
            self.canvas.set_can_focus(True)
            self.canvas.add_events(Gdk.EventMask.BUTTON_PRESS_MASK)
            self.canvas.connect("draw", self._on_draw)
            self.canvas.connect("button-press-event", self._canvas_press)
            root.pack_start(self.canvas, True, True, 0)

            panel = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=5)
            panel.set_size_request(380, -1)
            root.pack_start(panel, False, True, 0)

            top_row = Gtk.Box(orientation=Gtk.Orientation.HORIZONTAL, spacing=6)
            panel.pack_start(top_row, False, False, 0)
            self.pose_label = Gtk.Label(label="TF 等待中")
            self.pose_label.set_xalign(0)
            self.pose_label.get_style_context().add_class("tf-wait")
            top_row.pack_start(self.pose_label, True, True, 0)
            rotate = Gtk.Button(label="旋转 90°")
            rotate.connect("clicked", self._toggle_rotation)
            top_row.pack_start(rotate, False, False, 0)

            self.velocity_label = Gtk.Label(
                label="速度 0.00/0.00/0.00 | W/A/S/D/Q/E · Shift慢速 · 空格急停"
            )
            self.velocity_label.set_xalign(0)
            panel.pack_start(self.velocity_label, False, False, 0)

            frame = Gtk.Frame(label="站点坐标  x / y / yaw°")
            panel.pack_start(frame, False, False, 0)
            grid = Gtk.Grid(column_spacing=4, row_spacing=4)
            grid.set_border_width(5)
            frame.add(grid)
            for col, title in enumerate(("站点", "X", "Y", "角度", "采当前")):
                label = Gtk.Label(label=title)
                grid.attach(label, col, 0, 1, 1)
            labels = {
                "clue": "线索点",
                "ring": "环靶",
                "rotating": "旋转靶",
                "moving": "移动靶",
                "finish": "终点",
            }
            for row, name in enumerate(WAYPOINT_NAMES, 1):
                grid.attach(Gtk.Label(label=labels[name]), 0, row, 1, 1)
                values = []
                for col, (lower, upper, digits, step) in enumerate(
                    ((-10, 10, 2, 0.01), (-10, 10, 2, 0.01), (-360, 360, 1, 0.1)),
                    1,
                ):
                    spin = Gtk.SpinButton.new_with_range(lower, upper, step)
                    spin.set_digits(digits)
                    spin.connect("value-changed", self._coordinate_changed)
                    grid.attach(spin, col, row, 1, 1)
                    values.append(spin)
                self.fields[name] = values
                button = Gtk.Button(label="设为" + labels[name])
                button.connect("clicked", self._set_station, name)
                grid.attach(button, 4, row, 1, 1)

            corridor = Gtk.Box(orientation=Gtk.Orientation.HORIZONTAL, spacing=6)
            panel.pack_start(corridor, False, False, 0)
            corridor.pack_start(Gtk.Label(label="走廊 X"), False, False, 0)
            self.corridor_spin = Gtk.SpinButton.new_with_range(-10, 10, 0.01)
            self.corridor_spin.set_digits(2)
            self.corridor_spin.connect("value-changed", self._coordinate_changed)
            corridor.pack_start(self.corridor_spin, True, True, 0)
            set_corridor = Gtk.Button(label="设为走廊 X")
            set_corridor.connect("clicked", self._set_corridor)
            corridor.pack_start(set_corridor, False, False, 0)

            drive_frame = Gtk.Frame(label="按住微调")
            panel.pack_start(drive_frame, False, False, 0)
            drive_grid = Gtk.Grid(column_spacing=4, row_spacing=4)
            drive_grid.set_column_homogeneous(True)
            drive_grid.set_hexpand(True)
            drive_frame.add(drive_grid)
            buttons = (
                ("前进 (W)", 1, 0, "w"),
                ("左移 (A)", 0, 1, "a"),
                ("停止", 1, 1, "stop"),
                ("右移 (D)", 2, 1, "d"),
                ("左转 (Q)", 0, 2, "q"),
                ("后退 (S)", 1, 2, "s"),
                ("右转 (E)", 2, 2, "e"),
            )
            for title, col, row, key in buttons:
                button = Gtk.Button(label=title)
                if key == "stop":
                    # 网格中央“停止”按钮是真急停：按下立即清空按键状态并发送 /stop，
                    # 再兜底绑定 clicked，覆盖键盘激活等未触发 button-press 的路径
                    button.add_events(Gdk.EventMask.BUTTON_PRESS_MASK)
                    button.connect("button-press-event", self._button_press, "button:stop")
                    button.connect("clicked", self._stop)
                else:
                    button_key = "button:" + key
                    button.add_events(
                        Gdk.EventMask.BUTTON_PRESS_MASK | Gdk.EventMask.BUTTON_RELEASE_MASK
                    )
                    button.connect("button-press-event", self._button_press, button_key)
                    button.connect("button-release-event", self._button_release, button_key)
                drive_grid.attach(button, col, row, 1, 1)

            action_row = Gtk.Box(orientation=Gtk.Orientation.HORIZONTAL, spacing=6)
            action_row.set_homogeneous(True)
            panel.pack_start(action_row, False, False, 0)
            stop = Gtk.Button(label="空格 / 立即停止")
            stop.get_style_context().add_class("stop")
            stop.connect("clicked", self._stop)
            action_row.pack_start(stop, True, True, 0)
            save = Gtk.Button(label="保存并备份")
            save.get_style_context().add_class("save")
            save.connect("clicked", self._save)
            action_row.pack_start(save, True, True, 0)
            self.status = Gtk.Label(label=self.last_error)
            self.status.set_xalign(0)
            self.status.set_line_wrap(True)
            self.status.get_style_context().add_class("status-ok")
            panel.pack_start(self.status, False, False, 0)

        def _set_status(self, text, style="status-ok"):
            ctx = self.status.get_style_context()
            for cls in ("status-ok", "status-saved", "status-dirty", "status-err"):
                ctx.remove_class(cls)
            ctx.add_class(style)
            self.status.set_text(text)

        def _apply_waypoints_to_fields(self, waypoints):
            self._loading_fields = True
            try:
                for name in WAYPOINT_NAMES:
                    for spin, value in zip(self.fields[name], waypoints[name]):
                        spin.set_value(float(value))
                self.corridor_spin.set_value(float(waypoints["corridor_x"]))
            finally:
                self._loading_fields = False
            self.fields_initialized = True

        def _initialize_fields(self):
            try:
                state = self._request("GET", "/state")
                self.state = state
                self._apply_waypoints_to_fields(state["waypoints"])
                self.last_error = "本机服务已连接"
                self._set_status(self.last_error, "status-ok")
            except (URLError, TimeoutError, ValueError, KeyError) as error:
                self.last_error = "等待本机服务：{}".format(error)
                self._set_status(self.last_error, "status-err")

        def _payload(self):
            return {
                "waypoints": {
                    **{
                        name: [spin.get_value() for spin in self.fields[name]]
                        for name in WAYPOINT_NAMES
                    },
                    "corridor_x": self.corridor_spin.get_value(),
                }
            }

        def _set_station(self, _button, name):
            pose = self.state.get("x"), self.state.get("y"), self.state.get("yaw_deg")
            if not self.state.get("tf_ok") or any(value is None for value in pose):
                self._set_status("TF 尚未就绪，不能采点", "status-err")
                return
            self._loading_fields = True
            try:
                for spin, value in zip(self.fields[name], pose):
                    spin.set_value(value)
            finally:
                self._loading_fields = False
            self.dirty = True
            self.saved_notice = False
            self._set_status("已将当前 TF 填入 {}（未保存）".format(name), "status-dirty")
            self.canvas.queue_draw()

        def _set_corridor(self, _button):
            pose = self.state.get("x")
            if not self.state.get("tf_ok") or pose is None:
                self._set_status("TF 尚未就绪，不能采走廊 X", "status-err")
                return
            self._loading_fields = True
            try:
                self.corridor_spin.set_value(pose)
            finally:
                self._loading_fields = False
            self.dirty = True
            self.saved_notice = False
            self._set_status("已将当前 TF X 填入走廊（未保存）", "status-dirty")
            self.canvas.queue_draw()

        def _save(self, _button):
            try:
                result = self._request("POST", "/save", self._payload())
                self.state["waypoints"] = result["waypoints"]
                self.dirty = False
                self.saved_notice = True
                try:
                    preview_path = self._export_preview()
                    status = "已保存并备份：{}；预览图已更新：{}".format(
                        result["backup"], preview_path
                    )
                except Exception as error:
                    status = "已保存并备份：{}；预览图导出失败：{}".format(
                        result["backup"], error
                    )
                self._set_status(status, "status-saved")
                self.canvas.queue_draw()
            except (URLError, TimeoutError, ValueError, KeyError) as error:
                self._set_status("保存失败：{}".format(error), "status-err")

        def _stop(self, *_args):
            self.pressed_keys.clear()
            self.pressed_buttons.clear()
            self.shift_pressed = False
            try:
                self._request("POST", "/stop", {})
                if self.dirty:
                    self._set_status("已发送停止指令（仍有未保存坐标）", "status-dirty")
                else:
                    self.saved_notice = False
                    self._set_status("已发送停止指令", "status-ok")
            except (URLError, TimeoutError, ValueError):
                self._set_status("停止请求未送达；节点心跳超时会归零", "status-err")

        def _button_press(self, _widget, _event, key):
            if key == "button:stop":
                self._stop()
                return True
            self.pressed_buttons.add(key)
            return True

        def _button_release(self, _widget, _event, key):
            self.pressed_buttons.discard(key)
            return True

        def _canvas_press(self, _widget, _event):
            # 点击左侧地图即夺回键盘焦点，立刻恢复 W/A/S/D 控车
            self.canvas.grab_focus()
            return False

        def _focus_out(self, *_args):
            self._stop()
            return False

        def _focused_editor(self):
            focus = self.get_focus()
            return isinstance(focus, (Gtk.Entry, Gtk.SpinButton))

        def _key_press(self, _widget, event):
            # keyval_name 对死键/无符号键可能返回 None，统一降级为空串防御
            key = (Gdk.keyval_name(event.keyval) or "").lower()
            # 空格 / Esc 全局急停：即使焦点在 SpinButton 内也立即停车并夺回焦点
            if key in ("space", "spacebar", "escape"):
                self._stop()
                self.canvas.grab_focus()
                return True
            if self._focused_editor():
                return False
            if key in ("w", "s", "a", "d", "q", "e"):
                self.pressed_keys.add(key)
                self.shift_pressed = bool(event.state & Gdk.ModifierType.SHIFT_MASK)
                return True
            return False

        def _key_release(self, _widget, event):
            key = (Gdk.keyval_name(event.keyval) or "").lower()
            self.pressed_keys.discard(key)
            self.shift_pressed = bool(event.state & Gdk.ModifierType.SHIFT_MASK)
            return key in ("w", "s", "a", "d", "q", "e")

        def _button_command(self):
            keys = set(self.pressed_keys)
            keys.update(item.split(":", 1)[1] for item in self.pressed_buttons)
            linear = 0.08 if self.shift_pressed else 0.20
            angular = 0.22 if self.shift_pressed else 0.55
            return {
                "vx": linear * (int("w" in keys) - int("s" in keys)),
                "vy": linear * (int("a" in keys) - int("d" in keys)),
                "wz": angular * (int("q" in keys) - int("e" in keys)),
            }

        def _heartbeat(self):
            try:
                self._request("POST", "/cmd_vel", self._button_command())
                now = time.monotonic()
                if now - self.last_state_request >= 0.20:
                    self.state = self._request("GET", "/state")
                    pose = self.state
                    if not self.fields_initialized:
                        self._apply_waypoints_to_fields(pose["waypoints"])
                    pose_ctx = self.pose_label.get_style_context()
                    if pose.get("tf_ok"):
                        pose_ctx.remove_class("tf-wait")
                        pose_ctx.add_class("tf-ok")
                        self.pose_label.set_text(
                            "TF map (x={:.2f}, y={:.2f}, yaw={:.1f}°)".format(
                                pose["x"], pose["y"], pose["yaw_deg"]
                            )
                        )
                    else:
                        pose_ctx.remove_class("tf-ok")
                        pose_ctx.add_class("tf-wait")
                        self.pose_label.set_text("TF map -> base_footprint 等待中")
                    velocity = pose.get("velocity", {})
                    self.velocity_label.set_text(
                        "速度 {:.2f}/{:.2f}/{:.2f} | W/A/S/D/Q/E · Shift慢速 · 空格急停".format(
                            velocity.get("vx", 0.0),
                            velocity.get("vy", 0.0),
                            velocity.get("wz", 0.0),
                        )
                    )
                    self.last_state_request = now
                    self.last_error = "本机服务已连接"
                    if not self.dirty and not self.saved_notice:
                        self._set_status(self.last_error, "status-ok")
                    self.canvas.queue_draw()
            except (URLError, TimeoutError, ValueError, KeyError) as error:
                self.last_error = "本机服务连接中断：{}".format(error)
                self._set_status(self.last_error, "status-err")
            return True

        def _toggle_rotation(self, *_args):
            self.rotated = not self.rotated
            self.canvas.queue_draw()

        def _coordinate_changed(self, *_args):
            if self.fields_initialized and not self._loading_fields:
                self.dirty = True
                self.saved_notice = False
                self._set_status("有未保存的坐标修改，请点击「保存并备份」", "status-dirty")
            self.canvas.queue_draw()

        def _pixel(self, x, y):
            origin_x, origin_y, origin_yaw = self.state["map"]["origin"]
            resolution = self.state["map"]["resolution"]
            dx, dy = x - origin_x, y - origin_y
            cosine, sine = math.cos(origin_yaw), math.sin(origin_yaw)
            map_x = (cosine * dx + sine * dy) / resolution
            map_y = (-sine * dx + cosine * dy) / resolution
            return map_x, map_height - 1 - map_y

        def _to_screen(self, x, y, scale, offset_x, offset_y):
            pixel_x, pixel_y = self._pixel(x, y)
            if self.rotated:
                pixel_x, pixel_y = map_height - pixel_y, pixel_x
            return offset_x + pixel_x * scale, offset_y + pixel_y * scale

        def _on_draw(self, area, context):
            width = area.get_allocated_width()
            height = area.get_allocated_height()
            waypoints = self._preview_waypoints() if self.state else None
            self._render_map(context, width, height, waypoints)
            return False

        def _render_map(
            self, context, width, height, waypoints, draw_robot=True
        ):
            context.set_source_rgb(0.07, 0.10, 0.13)
            context.paint()
            rotated_width = map_height if self.rotated else map_width
            rotated_height = map_width if self.rotated else map_height
            scale = min((width - 20) / rotated_width, (height - 20) / rotated_height)
            offset_x = (width - rotated_width * scale) / 2
            offset_y = (height - rotated_height * scale) / 2
            context.save()
            context.translate(offset_x, offset_y)
            context.scale(scale, scale)
            if self.rotated:
                context.translate(map_height, 0)
                context.rotate(math.pi / 2)
            Gdk.cairo_set_source_pixbuf(context, pixbuf, 0, 0)
            context.paint()
            context.restore()

            if waypoints is not None:
                self._draw_overlays(
                    context, scale, offset_x, offset_y, waypoints, draw_robot
                )
            self._draw_legend(context, width, height)

        def _export_preview(self):
            width = 1000
            rotated_width = map_height if self.rotated else map_width
            rotated_height = map_width if self.rotated else map_height
            height = max(1, int(round(width * rotated_height / float(rotated_width))))
            preview_path = self.map_yaml.with_name("waypoints_preview.png")
            surface = cairo.ImageSurface(cairo.FORMAT_ARGB32, width, height)
            try:
                context = cairo.Context(surface)
                self._render_map(
                    context,
                    width,
                    height,
                    self._preview_waypoints(),
                    draw_robot=False,
                )
                surface.write_to_png(str(preview_path))
            finally:
                surface.finish()
            return preview_path

        def _preview_waypoints(self):
            waypoints = dict(self.state["waypoints"])
            for name in WAYPOINT_NAMES:
                waypoints[name] = [spin.get_value() for spin in self.fields[name]]
            old_corridor_x = _finite_number(waypoints.get("corridor_x"), "corridor_x")
            corridor_x = self.corridor_spin.get_value()
            waypoints["corridor_x"] = corridor_x
            route_via = dict(waypoints.get("route_via", {}))
            rotating = waypoints["rotating"]
            moving = waypoints["moving"]
            route_via.update(_target_route_via(
                route_via, old_corridor_x, corridor_x,
                rotating[1], rotating[2], moving[1], moving[2],
            ))
            waypoints["route_via"] = route_via
            return waypoints

        def _draw_overlays(
            self, context, scale, offset_x, offset_y, waypoints, draw_robot=True
        ):
            def trace(points):
                for index, point in enumerate(points):
                    px, py = self._to_screen(
                        point[0], point[1], scale, offset_x, offset_y
                    )
                    if index == 0:
                        context.move_to(px, py)
                    else:
                        context.line_to(px, py)

            context.set_line_width(2.0)
            context.set_source_rgba(1.0, 0.12, 0.78, 0.95)
            for baffle in waypoints.get("virtual_baffles", []) or []:
                trace(baffle)
                context.stroke()

            if "no_go_offset" in waypoints:
                self._draw_no_go_wall(context, waypoints, trace)

            context.set_source_rgba(1.0, 0.78, 0.22, 0.9)
            context.set_line_width(1.5)
            context.set_dash([8, 7])
            origin_x, origin_y, origin_yaw = map_metadata["origin"]
            map_height_world = map_height * map_metadata["resolution"]
            map_width_world = map_width * map_metadata["resolution"]
            corners = []
            for local_x, local_y in (
                (0.0, 0.0),
                (map_width_world, 0.0),
                (0.0, map_height_world),
                (map_width_world, map_height_world),
            ):
                corners.append((
                    origin_x + math.cos(origin_yaw) * local_x - math.sin(origin_yaw) * local_y,
                    origin_y + math.sin(origin_yaw) * local_x + math.cos(origin_yaw) * local_y,
                ))
            min_world_y = min(point[1] for point in corners)
            max_world_y = max(point[1] for point in corners)
            top = self._to_screen(
                corridor_x_at(waypoints, max_world_y),
                max_world_y,
                scale,
                offset_x,
                offset_y,
            )
            bottom = self._to_screen(
                corridor_x_at(waypoints, min_world_y),
                min_world_y,
                scale,
                offset_x,
                offset_y,
            )
            context.move_to(*top)
            context.line_to(*bottom)
            context.stroke()
            context.set_dash([])

            route_via = waypoints.get("route_via", {})
            route = [waypoints["start"]]
            route.extend(route_via.get("start_to_clue", []))
            route.append(waypoints["clue"])
            route.append(waypoints["ring"])
            route.extend(route_via.get("ring_to_rotating", []))
            route.append(waypoints["rotating"])
            route.extend(route_via.get("rotating_to_moving", []))
            route.append(waypoints["moving"])
            route.extend(route_via.get("moving_to_finish", []))
            route.append(waypoints["finish"])
            context.set_source_rgba(0.12, 0.92, 0.94, 0.95)
            context.set_line_width(2.5)
            trace(route)
            context.stroke()

            station_labels = {
                "start": "起点",
                "clue": "线索",
                "ring": "环靶",
                "rotating": "旋转靶",
                "moving": "移动靶",
                "finish": "终点",
            }
            colors = {
                "start": (0.95, 0.95, 0.95),
                "clue": (0.27, 0.75, 1.0),
                "ring": (1.0, 0.58, 0.18),
                "rotating": (0.80, 0.43, 1.0),
                "moving": (0.35, 0.91, 0.48),
                "finish": (1.0, 0.90, 0.25),
            }
            label_offsets = {
                "start": (-42, 18),
                "clue": (10, -14),
                "ring": (10, 18),
                "rotating": (10, -10),
                "moving": (10, -10),
                "finish": (10, 18),
            }
            for name, label in station_labels.items():
                point = waypoints.get(name)
                if not point:
                    continue
                px, py = self._to_screen(
                    point[0], point[1], scale, offset_x, offset_y
                )
                context.set_source_rgb(*colors[name])
                context.arc(px, py, 5.5, 0, 2 * math.pi)
                context.fill()
                self._draw_heading(
                    context,
                    px,
                    py,
                    math.radians(point[2]),
                )
                dx, dy = label_offsets.get(name, (9, -10))
                self._draw_text_label(context, px + dx, py + dy, label)

            if draw_robot and self.state.get("tf_ok"):
                robot_x, robot_y = self._to_screen(
                    self.state["x"], self.state["y"], scale, offset_x, offset_y
                )
                self._draw_robot(
                    context,
                    robot_x,
                    robot_y,
                    math.radians(self.state["yaw_deg"]),
                )

        def _screen_heading(self, yaw):
            if self.rotated:
                return math.sin(yaw), math.cos(yaw)
            return math.cos(yaw), -math.sin(yaw)

        def _draw_heading(self, context, x, y, yaw):
            heading_x, heading_y = self._screen_heading(yaw)
            length = 18.0
            tip_x = x + heading_x * length
            tip_y = y + heading_y * length
            context.set_source_rgba(0.94, 0.96, 1.0, 0.95)
            context.set_line_width(1.7)
            context.move_to(x, y)
            context.line_to(tip_x, tip_y)
            context.stroke()
            side_x, side_y = -heading_y, heading_x
            context.move_to(tip_x, tip_y)
            context.line_to(
                tip_x - heading_x * 5.0 + side_x * 3.5,
                tip_y - heading_y * 5.0 + side_y * 3.5,
            )
            context.line_to(
                tip_x - heading_x * 5.0 - side_x * 3.5,
                tip_y - heading_y * 5.0 - side_y * 3.5,
            )
            context.close_path()
            context.fill()

        def _draw_text_label(self, context, x, y, text):
            layout = PangoCairo.create_layout(context)
            layout.set_font_description(Pango.FontDescription("Sans Bold 10"))
            layout.set_text(text, -1)
            text_width, text_height = layout.get_pixel_size()
            padding_x, padding_y = 5.0, 3.0
            box_x = x
            box_y = y - text_height - padding_y
            box_width = text_width + padding_x * 2
            box_height = text_height + padding_y * 2
            radius = 4.0
            context.new_path()
            context.arc(
                box_x + box_width - radius,
                box_y + radius,
                radius,
                -math.pi / 2,
                0,
            )
            context.arc(
                box_x + box_width - radius,
                box_y + box_height - radius,
                radius,
                0,
                math.pi / 2,
            )
            context.arc(
                box_x + radius,
                box_y + box_height - radius,
                radius,
                math.pi / 2,
                math.pi,
            )
            context.arc(
                box_x + radius,
                box_y + radius,
                radius,
                math.pi,
                3 * math.pi / 2,
            )
            context.close_path()
            context.set_source_rgba(0.035, 0.055, 0.075, 0.88)
            context.fill()
            context.move_to(box_x + padding_x, box_y + padding_y)
            context.set_source_rgb(0.97, 0.98, 1.0)
            PangoCairo.show_layout(context, layout)

        def _draw_legend(self, context, width, height):
            items = (
                ("小车", (0.2, 1.0, 0.65), "box"),
                ("路线", (0.12, 0.92, 0.94), "line"),
                ("隔板/禁越线", (1.0, 0.12, 0.78), "line"),
                ("走廊X", (1.0, 0.78, 0.22), "dash"),
            )
            layout = PangoCairo.create_layout(context)
            layout.set_font_description(Pango.FontDescription("Sans 9"))
            total_width = 12
            measured = []
            for text, color, kind in items:
                layout.set_text(text, -1)
                tw, th = layout.get_pixel_size()
                measured.append((text, color, kind, tw, th))
                total_width += 16 + tw + 12
            box_x = 10.0
            box_h = 22.0
            box_y = max(8.0, float(height) - box_h - 8.0)
            context.set_source_rgba(0.035, 0.055, 0.075, 0.78)
            context.rectangle(box_x, box_y, min(float(width) - 20.0, float(total_width)), box_h)
            context.fill()
            cur_x = box_x + 8.0
            mid_y = box_y + box_h / 2.0
            for text, color, kind, tw, th in measured:
                context.set_source_rgb(*color)
                if kind == "box":
                    context.rectangle(cur_x, mid_y - 4.0, 10.0, 8.0)
                    context.fill()
                elif kind == "dash":
                    context.set_line_width(2.0)
                    context.set_dash([4, 3])
                    context.move_to(cur_x, mid_y)
                    context.line_to(cur_x + 12.0, mid_y)
                    context.stroke()
                    context.set_dash([])
                else:
                    context.set_line_width(2.2)
                    context.move_to(cur_x, mid_y)
                    context.line_to(cur_x + 12.0, mid_y)
                    context.stroke()
                cur_x += 16.0
                layout.set_text(text, -1)
                context.move_to(cur_x, mid_y - th / 2.0)
                context.set_source_rgb(0.92, 0.95, 0.98)
                PangoCairo.show_layout(context, layout)
                cur_x += tw + 12.0

        def _draw_no_go_wall(self, context, waypoints, trace):
            ring = waypoints["ring"]
            rotating = waypoints["rotating"]
            moving = waypoints["moving"]
            dx = moving[0] - ring[0]
            dy = moving[1] - ring[1]
            distance = math.hypot(dx, dy)
            rotating_yaw = math.radians(rotating[2])
            if distance < 0.05:
                tangent_x, tangent_y = -math.sin(rotating_yaw), math.cos(rotating_yaw)
            else:
                tangent_x, tangent_y = dx / distance, dy / distance
            normal_x, normal_y = -tangent_y, tangent_x
            if normal_x * math.cos(rotating_yaw) + normal_y * math.sin(rotating_yaw) <= 0.0:
                normal_x, normal_y = -normal_x, -normal_y

            stations = (ring, rotating, moving)
            normal_projection = [
                point[0] * normal_x + point[1] * normal_y
                for point in stations
            ]
            tangent_projection = [
                point[0] * tangent_x + point[1] * tangent_y
                for point in stations
            ]
            normal_base = max(normal_projection) + float(waypoints["no_go_offset"])
            along_start = min(tangent_projection) - 1.2
            along_end = max(tangent_projection) + 1.2
            context.set_source_rgba(1.0, 0.12, 0.78, 0.72)
            context.set_line_width(1.7)
            for normal_distance in (normal_base, normal_base + 0.04):
                start = (
                    tangent_x * along_start + normal_x * normal_distance,
                    tangent_y * along_start + normal_y * normal_distance,
                )
                end = (
                    tangent_x * along_end + normal_x * normal_distance,
                    tangent_y * along_end + normal_y * normal_distance,
                )
                trace((start, end))
                context.stroke()

        def _draw_robot(self, context, center_x, center_y, yaw):
            heading_x, heading_y = self._screen_heading(yaw)
            side_x, side_y = -heading_y, heading_x
            outline = (
                (center_x + heading_x * 18 + side_x * 11,
                 center_y + heading_y * 18 + side_y * 11),
                (center_x + heading_x * 18 - side_x * 11,
                 center_y + heading_y * 18 - side_y * 11),
                (center_x - heading_x * 14 - side_x * 11,
                 center_y - heading_y * 14 - side_y * 11),
                (center_x - heading_x * 14 + side_x * 11,
                 center_y - heading_y * 14 + side_y * 11),
            )
            context.set_source_rgba(0.25, 1.0, 0.62, 0.28)
            for index, point in enumerate(outline):
                context.move_to(*point) if index == 0 else context.line_to(*point)
            context.close_path()
            context.fill_preserve()
            context.set_source_rgb(0.2, 1.0, 0.65)
            context.set_line_width(2.0)
            context.stroke()
            tip = (
                center_x + heading_x * 26,
                center_y + heading_y * 26,
            )
            context.move_to(center_x, center_y)
            context.line_to(*tip)
            context.stroke()

        def _destroy(self, *_args):
            try:
                self._request("POST", "/stop", {})
            except (URLError, TimeoutError, ValueError):
                pass
            Gtk.main_quit()

    window = WaypointWindow()
    window.show_all()
    Gtk.main()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--mode", choices=("node", "host-ui"), default="node")
    parser.add_argument("--port", type=int, default=DEFAULT_PORT)
    parser.add_argument("--map-yaml", default="/ws/real_maps/field_map.yaml")
    parser.add_argument("--waypoints-yaml", default="/ws/real_maps/real_waypoints.yaml")
    args = parser.parse_args()
    if args.mode == "host-ui":
        run_host_ui(args.port, args.map_yaml)
    else:
        run_ros_node(args.port, args.map_yaml, args.waypoints_yaml)


if __name__ == "__main__":
    main()
