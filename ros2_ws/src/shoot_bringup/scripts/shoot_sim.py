#!/usr/bin/env python3
"""Evaluate simulation-only shots against Gazebo truth and moving target state."""

import math
import random

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String, UInt8, UInt32


ROBOT_FOOTPRINT = ((0.175, 0.15), (0.175, -0.15), (-0.175, -0.15), (-0.175, 0.15))
BASE_LINK_OFFSET_X = 0.04
FENCE_INNER_BOUNDS = (-1.78, 1.78)
PARTITION_BOUNDS = (
    (-0.6225, -0.5775, -0.10, 1.10),
    (0.5275, 0.5725, -0.10, 1.10),
)
TASK_CENTERS = {-1: (-1.10, 0.50), 0: (-1.10, 0.50), 1: (0.0, 0.50), 2: (1.10, 0.50)}
ROTATING_TAGS = {
    1: (0.150000, 0.000000),
    2: (0.046353, 0.142658),
    3: (-0.121353, 0.088168),
    4: (-0.121353, -0.088168),
    5: (0.046353, -0.142658),
}


def yaw_from_quaternion(q):
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


def projected_footprint(x, y, yaw):
    center_x = x + math.cos(yaw) * BASE_LINK_OFFSET_X
    center_y = y + math.sin(yaw) * BASE_LINK_OFFSET_X
    cosine = math.cos(yaw)
    sine = math.sin(yaw)
    return tuple(
        (center_x + cosine * local_x - sine * local_y,
         center_y + sine * local_x + cosine * local_y)
        for local_x, local_y in ROBOT_FOOTPRINT
    )


def body_center(x, y, yaw):
    return (
        x + math.cos(yaw) * BASE_LINK_OFFSET_X,
        y + math.sin(yaw) * BASE_LINK_OFFSET_X,
    )


def contains_all(points, center_x, center_y, size_x, size_y):
    half_x = size_x * 0.5
    half_y = size_y * 0.5
    return all(
        center_x - half_x - 1e-6 <= px <= center_x + half_x + 1e-6
        and center_y - half_y - 1e-6 <= py <= center_y + half_y + 1e-6
        for px, py in points
    )


def ring_score(error_x, error_z):
    radius = math.hypot(error_x, error_z)
    if radius <= 0.225 * 0.14:
        return 10
    if radius <= 0.225 * 0.31:
        return 9
    if radius <= 0.225 * 0.49:
        return 8
    if radius <= 0.225 * 0.67:
        return 7
    if radius <= 0.225 * 0.84:
        return 6
    return 0


def point_segment_distance(point, start, end):
    dx = end[0] - start[0]
    dy = end[1] - start[1]
    length_squared = dx * dx + dy * dy
    if length_squared == 0.0:
        return math.hypot(point[0] - start[0], point[1] - start[1])
    projection = ((point[0] - start[0]) * dx + (point[1] - start[1]) * dy) / length_squared
    projection = max(0.0, min(1.0, projection))
    nearest_x = start[0] + projection * dx
    nearest_y = start[1] + projection * dy
    return math.hypot(point[0] - nearest_x, point[1] - nearest_y)


def polygon_aabb_clearance(polygon, x_min, x_max, y_min, y_max):
    rectangle = (
        (x_min, y_min),
        (x_max, y_min),
        (x_max, y_max),
        (x_min, y_max),
    )
    axes = [(1.0, 0.0), (0.0, 1.0)]
    for index, point in enumerate(polygon):
        next_point = polygon[(index + 1) % len(polygon)]
        edge_x = next_point[0] - point[0]
        edge_y = next_point[1] - point[1]
        axes.append((-edge_y, edge_x))

    minimum_overlap = math.inf
    for axis_x, axis_y in axes:
        polygon_projection = [x * axis_x + y * axis_y for x, y in polygon]
        rectangle_projection = [x * axis_x + y * axis_y for x, y in rectangle]
        overlap = min(max(polygon_projection), max(rectangle_projection)) - max(
            min(polygon_projection), min(rectangle_projection)
        )
        if overlap < 0.0:
            minimum_overlap = None
            break
        axis_length = math.hypot(axis_x, axis_y)
        minimum_overlap = min(minimum_overlap, overlap / axis_length)
    if minimum_overlap is not None:
        return -minimum_overlap

    distance = math.inf
    for point in polygon:
        for index, start in enumerate(rectangle):
            end = rectangle[(index + 1) % len(rectangle)]
            distance = min(distance, point_segment_distance(point, start, end))
    for point in rectangle:
        for index, start in enumerate(polygon):
            end = polygon[(index + 1) % len(polygon)]
            distance = min(distance, point_segment_distance(point, start, end))
    return distance


def arena_clearance(polygon):
    low, high = FENCE_INNER_BOUNDS
    min_x = min(point[0] for point in polygon)
    max_x = max(point[0] for point in polygon)
    min_y = min(point[1] for point in polygon)
    max_y = max(point[1] for point in polygon)
    clearance = min(min_x - low, high - max_x, min_y - low, high - max_y)
    for x_min, x_max, y_min, y_max in PARTITION_BOUNDS:
        clearance = min(
            clearance,
            polygon_aabb_clearance(polygon, x_min, x_max, y_min, y_max),
        )
    return clearance


class ShootRequestLogger(Node):
    def __init__(self):
        super().__init__("shoot_sim")
        self.declare_parameter("projectile_speed", 15.0)
        self.declare_parameter("rotation_speed", 1.0)
        self.declare_parameter("moving_speed", 0.25)
        self.declare_parameter("moving_travel", 0.15)
        self.declare_parameter("trigger_delay_s", 0.0)
        self.declare_parameter("spread_yaw_deg", 0.0)
        self.declare_parameter("spread_pitch_deg", 0.0)
        self.declare_parameter("seed", 42)
        self.declare_parameter("check_collisions", True)
        self.projectile_speed = float(self.get_parameter("projectile_speed").value)
        self.rotation_speed = float(self.get_parameter("rotation_speed").value)
        self.moving_speed = float(self.get_parameter("moving_speed").value)
        self.moving_travel = float(self.get_parameter("moving_travel").value)
        self.trigger_delay_s = float(self.get_parameter("trigger_delay_s").value)
        self.spread_yaw_std = math.radians(float(self.get_parameter("spread_yaw_deg").value))
        self.spread_pitch_std = math.radians(float(self.get_parameter("spread_pitch_deg").value))
        self.check_collisions = bool(self.get_parameter("check_collisions").value)
        self.rng = random.Random(int(self.get_parameter("seed").value))
        if self.projectile_speed <= 0.0 or self.moving_travel <= 0.0:
            raise ValueError("projectile_speed and moving_travel must be positive")
        if self.trigger_delay_s < 0.0 or self.spread_yaw_std < 0.0 or self.spread_pitch_std < 0.0:
            raise ValueError("trigger delay and spread values must be non-negative")

        self.request_count = 0
        self.match_score = 0
        self.truth_pose = None
        self.start_sim_ns = None
        self.collisions = 0
        self.collision_active = False
        self.no_entry_violations = 0
        self.no_entry_active = False
        self.min_clearance = math.inf
        self.joint_states = {}
        self.selected_target_id = None
        self.finish_reported = False
        self.count_pub = self.create_publisher(UInt32, "/shoot_sim/request_count", 10)
        self.create_subscription(String, "/shoot", self.on_request, 10)
        self.create_subscription(Odometry, "/sim/ground_truth_odom", self.on_truth, 10)
        self.create_subscription(
            JointState, "/shoot_sim/rotating_joint_state",
            lambda message: self.on_joint_state(message, "rotor_joint"), 10,
        )
        self.create_subscription(
            JointState, "/shoot_sim/moving_joint_state",
            lambda message: self.on_joint_state(message, "moving_slide"), 10,
        )
        self.create_subscription(UInt8, "/shoot_sim/target_id", self.on_target_id, 10)
        self.create_subscription(Bool, "/shoot_sim/mission_complete", self.on_mission_complete, 10)
        self.get_logger().info(
            "Simulation hit model ready: truth odom and Gazebo joint states, projectile_speed={:.1f} m/s, "
            "trigger_delay={:.3f}s, collision_monitor={}".format(
                self.projectile_speed, self.trigger_delay_s, self.check_collisions
            )
        )

    def on_truth(self, message):
        pose = message.pose.pose
        self.truth_pose = (
            pose.position.x,
            pose.position.y,
            pose.position.z,
            yaw_from_quaternion(pose.orientation),
        )
        now_ns = self.get_clock().now().nanoseconds
        if self.start_sim_ns is None:
            self.start_sim_ns = now_ns
        footprint = projected_footprint(*self.truth_pose[:2], self.truth_pose[3])
        no_entry_active = any(py < -0.10 for _px, py in footprint)
        if no_entry_active and not self.no_entry_active:
            self.no_entry_violations += 1
        self.no_entry_active = no_entry_active
        if self.check_collisions:
            clearance = arena_clearance(footprint)
            self.min_clearance = min(self.min_clearance, clearance)
            if clearance <= 0.0:
                if not self.collision_active:
                    self.collisions += 1
                self.collision_active = True
            elif clearance >= 0.02:
                self.collision_active = False

    def on_joint_state(self, message, joint_name):
        stamp_ns = message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec
        if stamp_ns <= 0 or joint_name not in message.name:
            return
        index = message.name.index(joint_name)
        if index >= len(message.position):
            return
        position = float(message.position[index])
        previous = self.joint_states.get(joint_name)
        velocity = None
        if index < len(message.velocity):
            velocity = float(message.velocity[index])
        if previous is not None:
            previous_position, _previous_velocity, previous_stamp_ns = previous
            delta_time = (stamp_ns - previous_stamp_ns) / 1e9
            if delta_time <= 0.0:
                return
            if joint_name == "rotor_joint":
                delta = math.atan2(
                    math.sin(position - previous_position),
                    math.cos(position - previous_position),
                )
                position = previous_position + delta
                if velocity is None:
                    velocity = delta / delta_time
            elif velocity is None:
                velocity = (position - previous_position) / delta_time
        if velocity is None or not math.isfinite(velocity) or not math.isfinite(position):
            return
        self.joint_states[joint_name] = (position, velocity, stamp_ns)

    def _fresh_joint_state(self, joint_name):
        sample = self.joint_states.get(joint_name)
        if sample is None:
            return None
        position, velocity, stamp_ns = sample
        now_ns = self.get_clock().now().nanoseconds
        age_ns = now_ns - stamp_ns
        if age_ns < 0 or age_ns > 250_000_000:
            return None
        age = age_ns / 1e9
        return position + velocity * age, velocity, age, stamp_ns

    def _target_from_joint(self, target_id, stage, base, position):
        base_x, plane_y = base
        if stage == "rotating":
            local_y, local_z = ROTATING_TAGS[target_id]
            rotated_y = math.cos(position) * local_y - math.sin(position) * local_z
            rotated_z = math.sin(position) * local_y + math.cos(position) * local_z
            return base_x + rotated_y, plane_y, 0.26 + rotated_z
        if stage == "moving":
            return base_x + position, plane_y, 0.26
        return base_x, plane_y, 0.26

    def on_target_id(self, message):
        self.selected_target_id = int(message.data)

    def on_mission_complete(self, message):
        if message.data:
            self._report_finish_zone(final=True)

    def _report_finish_zone(self, final):
        if self.finish_reported or self.truth_pose is None:
            return
        x, y, _z, yaw = self.truth_pose
        center_x, center_y = body_center(x, y, yaw)
        distance = math.hypot(center_x - 1.60, center_y - 1.60)
        corners = projected_footprint(x, y, yaw)
        inside = contains_all(corners, 1.60, 1.60, 0.40, 0.40)
        xs = [point[0] for point in corners]
        ys = [point[1] for point in corners]
        min_clearance_cm = self.min_clearance * 100.0
        elapsed = 0.0
        if self.start_sim_ns is not None:
            elapsed = max(0.0, (self.get_clock().now().nanoseconds - self.start_sim_ns) / 1e9)
        self.get_logger().info(
            "RESULT finish_zone body_inside={} center=({:.3f},{:.3f}) base_footprint=({:.3f},{:.3f}) yaw_deg={:.1f} "
            "bounds_x=({:.3f},{:.3f}) bounds_y=({:.3f},{:.3f}) center_error_cm={:.2f} zone=0.40x0.40 "
            "collisions={} no_entry_violations={} min_clearance_cm={:.2f} total_sim_sec={:.3f}".format(
                inside, center_x, center_y, x, y, math.degrees(yaw), min(xs), max(xs),
                min(ys), max(ys), distance * 100.0, self.collisions, self.no_entry_violations,
                min_clearance_cm, elapsed
            )
        )
        self.finish_reported = True

    def _target_stage(self, target_id):
        if target_id == 0:
            return "ring", -1, (-1.10, -1.40), 0.26, 0.45
        if target_id in ROTATING_TAGS:
            return "rotating", 1, (0.0, -1.00), None, 0.05
        if target_id in range(6, 9):
            return "moving", 2, (1.10, -1.00), 0.26, 0.05
        return None

    def _evaluate_shot(self, target_id):
        if self.truth_pose is None:
            return "truth_pose=UNAVAILABLE"
        stage_info = self._target_stage(target_id)
        if stage_info is None:
            return "target_id={} status=UNAVAILABLE".format(target_id)
        stage, task_index, target_base, target_z, target_size = stage_info
        joint_name = None
        joint_position = 0.0
        joint_velocity = 0.0
        joint_age = 0.0
        joint_stamp_ns = 0
        if stage != "ring":
            joint_name = "rotor_joint" if stage == "rotating" else "moving_slide"
            joint_sample = self._fresh_joint_state(joint_name)
            if joint_sample is None:
                return "target_id={} status=JOINT_STATE_UNAVAILABLE joint={}".format(
                    target_id, joint_name
                )
            joint_position, joint_velocity, joint_age, joint_stamp_ns = joint_sample

        x, y, _body_z, yaw = self.truth_pose
        center_x, center_y = body_center(x, y, yaw)
        footprint = projected_footprint(x, y, yaw)
        task_x, task_y = TASK_CENTERS[task_index]
        in_task = contains_all(footprint, task_x, task_y, 0.38, 0.32)
        task_center_error = math.hypot(center_x - task_x, center_y - task_y)
        muzzle_x, muzzle_y, muzzle_z = center_x, center_y, 0.26
        target_now = self._target_from_joint(
            target_id, stage, target_base, joint_position
        )
        target_x, target_y, target_z = target_now
        shot_yaw = yaw
        if self.spread_yaw_std > 0.0:
            shot_yaw += self.rng.gauss(0.0, self.spread_yaw_std)
        forward_y = math.sin(shot_yaw)
        if abs(forward_y) < 1e-4:
            return "target_id={} status=BEAM_PARALLEL_TO_TARGET".format(target_id)
        travel_y = (target_y - muzzle_y) / forward_y
        if travel_y <= 0.0:
            return "target_id={} status=TARGET_BEHIND_SHOOTER".format(target_id)

        # The shot follows the chassis heading and is pitched to the selected target's
        # current height. Lateral alignment is therefore a real miss distance.
        impact_x = muzzle_x + math.cos(shot_yaw) * travel_y
        if self.spread_pitch_std > 0.0:
            horizontal_to_aim = math.hypot(target_y - muzzle_y, target_x - muzzle_x)
            aim_pitch = math.atan2(target_z - muzzle_z, horizontal_to_aim)
            shot_pitch = aim_pitch + self.rng.gauss(0.0, self.spread_pitch_std)
            impact_z = muzzle_z + math.tan(shot_pitch) * math.hypot(
                travel_y, impact_x - muzzle_x
            )
        else:
            impact_z = target_z
        flight_distance = math.sqrt(
            travel_y * travel_y
            + (impact_x - muzzle_x) ** 2
            + (impact_z - muzzle_z) ** 2
        )
        flight_time = flight_distance / self.projectile_speed
        target_impact_position = joint_position + joint_velocity * (
            self.trigger_delay_s + flight_time
        )
        target_impact_x, _target_impact_y, target_impact_z = self._target_from_joint(
            target_id, stage, target_base, target_impact_position
        )
        error_x = impact_x - target_impact_x
        error_z = impact_z - target_impact_z
        if stage == "ring":
            score = ring_score(error_x, error_z)
            result = "RING_{}".format(score) if score else "MISS"
        else:
            score = 10 if abs(error_x) <= target_size * 0.5 and abs(error_z) <= target_size * 0.5 else 0
            result = "HIT" if score else "MISS"
        self.match_score += score
        xs = [point[0] for point in footprint]
        ys = [point[1] for point in footprint]
        return (
            "stage={} target_id={} body_pose=({:.3f},{:.3f},{:.1f}deg) base_footprint=({:.3f},{:.3f}) "
            "flight_ms={:.1f} impact_error_x_cm={:.2f} impact_error_z_cm={:.2f} "
            "body_in_task={} task_center_error_cm={:.2f} task_center=({:.2f},{:.2f}) "
            "target_now_x={:.3f} target_impact_x={:.3f} joint={} joint_position_now={:.6f} "
            "joint_velocity={:.6f} joint_age_ms={:.1f} joint_stamp_sec={:.3f} "
            "rotor_joint_angle_rad={:.6f} moving_slide_position_m={:.6f} "
            "body_bounds_x=({:.3f},{:.3f}) body_bounds_y=({:.3f},{:.3f}) result={} "
            "shot_score={} match_score={} collisions={} min_clearance_cm={:.2f} "
            "trigger_delay_s={:.3f} shot_yaw_deg={:.3f}".format(
                stage,
                target_id,
                center_x,
                center_y,
                math.degrees(yaw),
                x,
                y,
                flight_time * 1000.0,
                error_x * 100.0,
                error_z * 100.0,
                in_task,
                task_center_error * 100.0,
                task_x,
                task_y,
                target_x,
                target_impact_x,
                joint_name or "none",
                joint_position,
                joint_velocity,
                joint_age * 1000.0,
                joint_stamp_ns / 1e9 if joint_stamp_ns else 0.0,
                joint_position if stage == "rotating" else 0.0,
                joint_position if stage == "moving" else 0.0,
                min(xs),
                max(xs),
                min(ys),
                max(ys),
                result,
                score,
                self.match_score,
                self.collisions,
                self.min_clearance * 100.0,
                self.trigger_delay_s,
                math.degrees(shot_yaw),
            )
        )

    def on_request(self, message):
        self.request_count += 1
        count = UInt32()
        count.data = self.request_count
        self.count_pub.publish(count)
        if message.data != "fire":
            self.get_logger().warning(
                "SHOT_EVAL request={} ignored unexpected payload={!r}".format(
                    self.request_count, message.data
                )
            )
            return
        if self.selected_target_id is None:
            verdict = "target_id=UNAVAILABLE"
        else:
            verdict = self._evaluate_shot(self.selected_target_id)
        self.get_logger().info(
            "SHOT_EVAL request={} payload=fire {}".format(self.request_count, verdict)
        )


def main(args=None):
    rclpy.init(args=args)
    node = ShootRequestLogger()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
