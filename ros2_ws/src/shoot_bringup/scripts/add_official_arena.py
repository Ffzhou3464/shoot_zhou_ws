#!/usr/bin/env python3
"""Add the measured AIC 2026 field fixtures and target models to a map world."""

import argparse
import xml.etree.ElementTree as ET
from pathlib import Path


def add_box_model(world, model_name, x, y, z, sx, sy, sz, color, collision=True):
    model = ET.SubElement(world, "model", {"name": model_name})
    ET.SubElement(model, "static").text = "true"
    link = ET.SubElement(model, "link", {"name": "link"})
    ET.SubElement(link, "pose").text = "{} {} {} 0 0 0".format(x, y, z)
    if collision:
        item = ET.SubElement(link, "collision", {"name": "collision"})
        geometry = ET.SubElement(item, "geometry")
        box = ET.SubElement(geometry, "box")
        ET.SubElement(box, "size").text = "{} {} {}".format(sx, sy, sz)
    visual = ET.SubElement(link, "visual", {"name": "visual"})
    geometry = ET.SubElement(visual, "geometry")
    box = ET.SubElement(geometry, "box")
    ET.SubElement(box, "size").text = "{} {} {}".format(sx, sy, sz)
    material = ET.SubElement(visual, "material")
    ET.SubElement(material, "ambient").text = color
    ET.SubElement(material, "diffuse").text = color
    return model


def add_floor_texture(world, model_name, x, y, sx, sy, texture):
    model = ET.SubElement(world, "model", {"name": model_name})
    ET.SubElement(model, "static").text = "true"
    link = ET.SubElement(model, "link", {"name": "link"})
    visual = ET.SubElement(link, "visual", {"name": "visual"})
    ET.SubElement(visual, "pose").text = "{} {} 0.018 0 0 0".format(x, y)
    geometry = ET.SubElement(visual, "geometry")
    plane = ET.SubElement(geometry, "plane")
    ET.SubElement(plane, "normal").text = "0 0 1"
    ET.SubElement(plane, "size").text = "{} {}".format(sx, sy)
    material = ET.SubElement(visual, "material")
    ET.SubElement(material, "ambient").text = "1 1 1 1"
    ET.SubElement(material, "diffuse").text = "1 1 1 1"
    pbr = ET.SubElement(material, "pbr")
    metal = ET.SubElement(pbr, "metal")
    ET.SubElement(metal, "albedo_map").text = texture
    ET.SubElement(metal, "roughness").text = "0.98"


def add_clue_stand(world):
    model = ET.SubElement(world, "model", {"name": "official_clue_board"})
    ET.SubElement(model, "static").text = "true"
    link = ET.SubElement(model, "link", {"name": "board"})
    visual = ET.SubElement(link, "visual", {"name": "clue_art"})
    ET.SubElement(visual, "pose").text = "-1.779 1.15 0.16 1.57079632679 0 1.57079632679"
    geometry = ET.SubElement(visual, "geometry")
    plane = ET.SubElement(geometry, "plane")
    ET.SubElement(plane, "normal").text = "0 0 1"
    ET.SubElement(plane, "size").text = "0.18 0.24"
    material = ET.SubElement(visual, "material")
    ET.SubElement(material, "ambient").text = "1 1 1 1"
    ET.SubElement(material, "diffuse").text = "1 1 1 1"
    metal = ET.SubElement(ET.SubElement(material, "pbr"), "metal")
    ET.SubElement(metal, "albedo_map").text = "model://shoot_clue_board/materials/textures/clue_board.png"
    ET.SubElement(metal, "roughness").text = "0.98"


def append_field(world):
    # Field center is (0, 0); targets face the start side at positive y.
    add_box_model(world, "official_field_floor", 0, 0, 0.002, 3.60, 3.60, 0.004, "0.82 0.82 0.79 1", collision=False)
    fence_color = "0.78 0.79 0.77 1"
    add_box_model(world, "fence_west", -1.80, 0, 0.15, 0.04, 3.60, 0.30, fence_color)
    add_box_model(world, "fence_east", 1.80, 0, 0.15, 0.04, 3.60, 0.30, fence_color)
    add_box_model(world, "fence_north", 0, -1.80, 0.15, 3.60, 0.04, 0.30, fence_color)
    add_box_model(world, "fence_south", 0, 1.80, 0.15, 3.60, 0.04, 0.30, fence_color)
    add_floor_texture(world, "start_area", -1.60, 1.60, 0.40, 0.40, "model://shoot_clue_board/materials/textures/start.png")
    add_floor_texture(world, "finish_area", 1.60, 1.60, 0.40, 0.40, "model://shoot_clue_board/materials/textures/finish.png")
    add_box_model(world, "blue_recognition_zone", -1.60, 1.15, 0.008, 0.40, 0.34, 0.012, "0.02 0.31 0.82 1", collision=False)
    add_clue_stand(world)
    for index, x in enumerate((-1.10, 0.0, 1.10), 1):
        add_floor_texture(world, "task_point_{}_label".format(index), x, 0.50, 0.38, 0.32,
                          "model://shoot_clue_board/materials/textures/task_{}.png".format(index))
    for index, x in enumerate((-0.60, 0.55), 1):
        add_box_model(world, "task_partition_{}".format(index), x, 0.50, 0.15, 0.045, 1.20, 0.30, "0.19 0.20 0.22 1")
    for offset in range(7):
        add_box_model(world, "no_entry_stripe_{}".format(offset), 1.40, 0.40 + offset * 0.10, 0.013, 0.52, 0.045, 0.006,
                      "0.85 0.14 0.12 1", collision=False)
    add_floor_texture(world, "no_entry_label", 1.40, 1.18, 0.42, 0.30,
                      "model://shoot_clue_board/materials/textures/no_entry.png")
    for model_name, pose in (
        ("shoot_ring_target", "-1.10 -1.40 0.26 0 0 -1.57079632679"),
        ("shoot_rotating_target", "0 -1.00 0 0 0 -1.57079632679"),
        ("shoot_moving_target", "1.10 -1.00 0 0 0 -1.57079632679"),
    ):
        include = ET.SubElement(world, "include")
        ET.SubElement(include, "uri").text = "model://" + model_name
        ET.SubElement(include, "name").text = model_name
        ET.SubElement(include, "pose").text = pose


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--input", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    tree = ET.parse(args.input)
    root = tree.getroot()
    world = root.find("world")
    if world is None:
        raise ValueError("Generated SDF has no <world>")
    append_field(world)
    ET.indent(root, space="  ")
    args.output.parent.mkdir(parents=True, exist_ok=True)
    tree.write(args.output, encoding="utf-8", xml_declaration=True)
    print("Added 3.6 m field, fences, stations, clue board, partitions and three target models")


if __name__ == "__main__":
    main()
