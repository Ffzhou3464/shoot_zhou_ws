#!/usr/bin/env python3
"""Convert the Catkin model URDF into a Gazebo Sim model for Jazzy."""

import argparse
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path


WHEEL_JOINTS = {
    "joint_left_w",
    "joint_left_s",
    "joint_right_w",
    "joint_right_s",
}


def set_text(parent, tag, value):
    child = parent.find(tag)
    if child is None:
        child = ET.SubElement(parent, tag)
    child.text = str(value)
    return child


def set_box(collision, size, pose):
    geometry = collision.find("geometry")
    if geometry is None:
        geometry = ET.SubElement(collision, "geometry")
    geometry.clear()
    box = ET.SubElement(geometry, "box")
    set_text(box, "size", size)
    set_text(collision, "pose", pose)


def set_low_friction(collision, coefficient="0.05"):
    surface = collision.find("surface")
    if surface is None:
        surface = ET.SubElement(collision, "surface")
    friction = surface.find("friction")
    if friction is None:
        friction = ET.SubElement(surface, "friction")
    ode = friction.find("ode")
    if ode is None:
        ode = ET.SubElement(friction, "ode")
    set_text(ode, "mu", coefficient)
    set_text(ode, "mu2", coefficient)


def set_wheel_cylinder(collision):
    geometry = collision.find("geometry")
    if geometry is None:
        geometry = ET.SubElement(collision, "geometry")
    geometry.clear()
    cylinder = ET.SubElement(geometry, "cylinder")
    set_text(cylinder, "radius", "0.0435")
    set_text(cylinder, "length", "0.050")
    set_text(collision, "pose", "0 0 0 -1.57079632679 0 0")

    set_low_friction(collision)


def configure_sensors(model, scan_source):
    if scan_source == "map":
        for link in model.findall("link"):
            for sensor in list(link.findall("sensor")):
                if sensor.get("type") == "ray":
                    link.remove(sensor)

    sensors = list(model.iter("sensor"))
    if not sensors:
        raise ValueError("Converted URDF contains no sensors")

    for sensor in sensors:
        for plugin in list(sensor.findall("plugin")):
            sensor.remove(plugin)

        sensor_type = sensor.get("type")
        if sensor_type == "ray":
            sensor.set("type", "gpu_lidar")
            set_text(sensor, "topic", "/scan")
            set_text(sensor, "gz_frame_id", "laser_link")
            set_text(sensor, "update_rate", "10")
            ray = sensor.find("ray")
            if ray is None:
                raise ValueError("The original lidar sensor has no ray configuration")
            horizontal = ray.find("scan/horizontal")
            if horizontal is None:
                raise ValueError("The original lidar has no horizontal scan configuration")
            set_text(horizontal, "samples", "360")
            vertical = ray.find("scan/vertical")
            if vertical is None:
                scan = ray.find("scan")
                vertical = ET.SubElement(scan, "vertical")
            set_text(vertical, "samples", "1")
            set_text(vertical, "resolution", "1")
            set_text(vertical, "min_angle", "0")
            set_text(vertical, "max_angle", "0")
        elif sensor_type == "camera":
            set_text(sensor, "topic", "/camera/image_raw")
            set_text(sensor, "gz_frame_id", "camera_link")
            # At 10 Hz the cart advances 2.5 cm per frame at its nominal speed,
            # while keeping the VM's EKF and Nav2 loops responsive.
            set_text(sensor, "update_rate", "10")
            sensor_pose = set_text(sensor, "pose", "0.08 0 0 0 0 0")
            sensor_pose.set("relative_to", "camera_link")
            image = sensor.find("camera/image")
            if image is None:
                raise ValueError("The original camera has no image configuration")
            set_text(image, "width", "640")
            set_text(image, "height", "480")
            camera = sensor.find("camera")
            if camera is None:
                raise ValueError("The original camera sensor has no camera element")
            set_text(camera, "horizontal_fov", "0.88954754257")
            # Match Gazebo's actual projection principal point and focal lengths
            # to the ROS 1 camera calibration used by OpenCV PnP.
            lens = camera.find("lens")
            if lens is None:
                lens = ET.SubElement(camera, "lens")
            set_text(lens, "type", "gnomonical")
            set_text(lens, "scale_to_hfov", "false")
            intrinsics = lens.find("intrinsics")
            if intrinsics is None:
                intrinsics = ET.SubElement(lens, "intrinsics")
            for name, value in (
                ("fx", "671.38664"),
                ("fy", "668.23485"),
                ("cx", "332.71825"),
                ("cy", "274.53603"),
                ("s", "0"),
            ):
                set_text(intrinsics, name, value)
            distortion = camera.find("distortion")
            if distortion is None:
                distortion = ET.SubElement(camera, "distortion")
            for name, value in (
                ("k1", "-0.496545"),
                ("k2", "0.234349"),
                ("k3", "0"),
                ("p1", "-0.012381"),
                ("p2", "-0.004793"),
            ):
                set_text(distortion, name, value)
            set_text(distortion, "center", "0.519872265625 0.5719500625")
        else:
            raise ValueError("Unsupported sensor type in Abot URDF: {}".format(sensor_type))

        set_text(sensor, "always_on", "true")

    # gz sdf -p folds fixed URDF links into their parent and retains base_imu
    # as a named frame. Attach the sensor to the surviving chassis link while
    # preserving the original IMU frame as its pose reference.
    imu_link = next((link for link in model.findall("link") if link.get("name") == "base_footprint"), None)
    if imu_link is None:
        raise ValueError("Converted Abot model has no base_footprint link for the IMU")
    imu = ET.SubElement(imu_link, "sensor", {"name": "abot_imu", "type": "imu"})
    ET.SubElement(imu, "pose", {"relative_to": "base_imu"}).text = "0 0 0 0 0 0"
    set_text(imu, "always_on", "true")
    set_text(imu, "update_rate", "50")
    set_text(imu, "topic", "/imu/data")
    set_text(imu, "gz_frame_id", "base_imu")
    imu_data = ET.SubElement(imu, "imu")
    for measurement in ("angular_velocity", "linear_acceleration"):
        section = ET.SubElement(imu_data, measurement)
        for axis in ("x", "y", "z"):
            ET.SubElement(section, axis)


def configure_collisions(model):
    links = {link.get("name"): link for link in model.findall("link")}
    base = links.get("base_footprint")
    if base is None:
        raise ValueError("Converted Abot model has no base_footprint link")

    base_collision = next(
        (collision for collision in base.findall("collision")
         if "base_link" in collision.get("name", "")),
        None,
    )
    if base_collision is None:
        raise ValueError("Converted Abot model has no chassis collision")
    # Express the ROS 1 35 x 30 cm base_link footprint in base_footprint coordinates.
    set_box(base_collision, "0.35 0.30 0.15", "0.04 0 0.085 0 0 0")
    set_low_friction(base_collision)

    for collision in list(base.findall("collision")):
        if collision is not base_collision:
            base.remove(collision)

    model.set("xmlns:gz", "http://gazebosim.org/schema")
    for wheel_name in ("link_left_w", "link_left_s", "link_right_w", "link_right_s"):
        wheel = links.get(wheel_name)
        collision = wheel.find("collision") if wheel is not None else None
        if collision is None:
            raise ValueError("Converted Abot model has no collision for {}".format(wheel_name))
        set_wheel_cylinder(collision)

    for joint in model.findall("joint"):
        if joint.get("name") not in WHEEL_JOINTS:
            continue
        axis = joint.find("axis")
        if axis is None:
            raise ValueError("Wheel joint {} has no axis".format(joint.get("name")))
        dynamics = axis.find("dynamics")
        if dynamics is None:
            dynamics = ET.SubElement(axis, "dynamics")
        set_text(dynamics, "damping", "0.5")

        limit = axis.find("limit")
        if limit is None:
            limit = ET.SubElement(axis, "limit")
        set_text(limit, "lower", "-100000")
        set_text(limit, "upper", "100000")
        set_text(limit, "effort", "100")
        set_text(limit, "velocity", "15")


def configure_materials(model):
    for material in model.iter("material"):
        for script in list(material.findall("script")):
            material.remove(script)
        if material.find("diffuse") is None:
            set_text(material, "diffuse", "0.65 0.65 0.65 1")
        if material.find("ambient") is None:
            set_text(material, "ambient", "0.35 0.35 0.35 1")


def add_planar_velocity_control(model):
    plugin = ET.SubElement(
        model,
        "plugin",
        {
            "filename": "gz-sim-velocity-control-system",
            "name": "gz::sim::systems::VelocityControl",
        },
    )
    set_text(plugin, "topic", "/cmd_vel")


def convert(gz, urdf, output, scan_source):
    result = subprocess.run(
        [gz, "sdf", "-p", str(urdf)],
        check=True,
        capture_output=True,
        text=True,
    )
    root = ET.fromstring(result.stdout)
    model = root.find("model")
    if model is None:
        raise ValueError("Gazebo did not produce an SDF model from the Abot URDF")

    for uri in model.iter("uri"):
        if uri.text and uri.text.startswith("package://abot_model/meshes/"):
            uri.text = uri.text.replace("package://abot_model/meshes/", "model://abot_model/meshes/")

    configure_collisions(model)
    configure_sensors(model, scan_source)
    configure_materials(model)
    add_planar_velocity_control(model)
    # Ground-truth pose drives map ray casting; the EKF input below is also
    # generated from Gazebo truth, instead of the simulated wheel dynamics.
    truth = ET.SubElement(model, "plugin", {
        "filename": "gz-sim-odometry-publisher-system",
        "name": "gz::sim::systems::OdometryPublisher",
    })
    set_text(truth, "odom_topic", "/sim/ground_truth_odom")
    set_text(truth, "odom_frame", "map")
    set_text(truth, "robot_base_frame", "base_footprint")
    set_text(truth, "dimensions", "3D")
    set_text(truth, "odom_publish_frequency", "20")

    ET.indent(root, space="  ")
    output = Path(output)
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(ET.tostring(root, encoding="unicode") + "\n", encoding="utf-8")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--gz", required=True)
    parser.add_argument("--input", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--scan-source", choices=("map", "gazebo"), required=True)
    args = parser.parse_args()
    convert(args.gz, args.input, args.output, args.scan_source)


if __name__ == "__main__":
    main()
