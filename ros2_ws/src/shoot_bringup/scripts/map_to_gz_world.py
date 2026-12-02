#!/usr/bin/env python3
"""Build a local Gazebo world from the same occupancy grid used by Nav2."""

import argparse
from pathlib import Path

from map_io import parse_map_yaml, read_pgm


def row_runs(row):
    start = None
    for column, occupied in enumerate(row):
        if occupied and start is None:
            start = column
        elif not occupied and start is not None:
            yield start, column - 1
            start = None
    if start is not None:
        yield start, len(row) - 1


def rectangles_from_grid(grid):
    """Merge equal adjacent row runs into rectangles without filling free cells."""
    height = len(grid)
    active = {}
    rectangles = []
    for row_index, row in enumerate(grid):
        runs = set(row_runs(row))
        for run, start_row in list(active.items()):
            if run not in runs:
                rectangles.append((run[0], run[1], start_row, row_index - 1))
                del active[run]
        for run in sorted(runs):
            active.setdefault(run, row_index)
    for run, start_row in active.items():
        rectangles.append((run[0], run[1], start_row, height - 1))
    return rectangles


def render_world(width, height, pixels, resolution, origin_x, origin_y, threshold, negate, render_engine, ground_only):
    occupied = []
    for row_index in range(height):
        row = []
        for column in range(width):
            value = pixels[row_index * width + column]
            probability = value / 255.0 if negate else 1.0 - value / 255.0
            row.append(probability > threshold)
        occupied.append(row)

    rects = [] if ground_only else rectangles_from_grid(occupied)
    world = [
        '<?xml version="1.0"?>',
        '<sdf version="1.9">',
        '  <world name="shoot_world">',
        '    <physics name="1ms" type="ignored">',
        '      <max_step_size>0.005</max_step_size>',
        '      <real_time_factor>1.0</real_time_factor>',
        '    </physics>',
        '    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>',
        '    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>',
        '    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>',
        '    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">',
        '      <render_engine>{}</render_engine>'.format(render_engine),
        '    </plugin>',
        '    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>',
        '    <gravity>0 0 -9.81</gravity>',
        '    <scene><shadows>false</shadows></scene>',
        '    <light name="sun" type="directional">',
        '      <pose>0 0 10 0 0 0</pose>',
        '      <cast_shadows>false</cast_shadows>',
        '      <diffuse>0.8 0.8 0.8 1</diffuse>',
        '      <specular>0.2 0.2 0.2 1</specular>',
        '      <direction>-0.5 0.1 -0.9</direction>',
        '    </light>',
        '    <model name="ground_plane">',
        '      <static>true</static>',
        '      <link name="ground">',
        '        <collision name="collision"><geometry><plane><normal>0 0 1</normal><size>20 20</size></plane></geometry></collision>',
        '        <visual name="visual"><geometry><plane><normal>0 0 1</normal><size>20 20</size></plane></geometry><material><ambient>0.75 0.75 0.75 1</ambient><diffuse>0.75 0.75 0.75 1</diffuse></material></visual>',
        '      </link>',
        '    </model>',
        '    <model name="shoot_map_obstacles">',
        '      <static>true</static>',
    ]

    wall_height = 0.32
    for index, (col0, col1, row0, row1) in enumerate(rects):
        cells_x = col1 - col0 + 1
        cells_y = row1 - row0 + 1
        size_x = cells_x * resolution
        size_y = cells_y * resolution
        center_x = origin_x + (col0 + cells_x / 2.0) * resolution
        center_y = origin_y + (height - row0 - cells_y / 2.0) * resolution
        world.extend([
            '      <link name="wall_{:04d}">'.format(index),
            '        <pose>{:.6f} {:.6f} {:.6f} 0 0 0</pose>'.format(center_x, center_y, wall_height / 2.0),
            '        <collision name="collision"><geometry><box><size>{:.6f} {:.6f} {:.6f}</size></box></geometry></collision>'.format(size_x, size_y, wall_height),
            '        <visual name="visual"><geometry><box><size>{:.6f} {:.6f} {:.6f}</size></box></geometry><material><ambient>0.25 0.30 0.38 1</ambient><diffuse>0.25 0.30 0.38 1</diffuse></material></visual>'.format(size_x, size_y, wall_height),
            '      </link>',
        ])
    world.extend(['    </model>', '  </world>', '</sdf>', ''])
    return "\n".join(world), len(rects)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--map", required=True)
    parser.add_argument("--yaml", required=True)
    parser.add_argument("--output", required=True)
    parser.add_argument("--render-engine", choices=("ogre", "ogre2"), default="ogre")
    parser.add_argument("--ground-only", action="store_true")
    args = parser.parse_args()

    width, height, pixels = read_pgm(args.map)
    resolution, origin_x, origin_y, threshold, negate, _ = parse_map_yaml(args.yaml)
    world, rectangle_count = render_world(
        width, height, pixels, resolution, origin_x, origin_y, threshold, negate,
        args.render_engine, args.ground_only
    )
    output = Path(args.output)
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(world, encoding="utf-8")
    print("Generated {} from {} occupied map rectangles".format(output, rectangle_count))


if __name__ == "__main__":
    main()
