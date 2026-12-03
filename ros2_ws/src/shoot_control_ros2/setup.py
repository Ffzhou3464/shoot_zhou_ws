from glob import glob
import os

from setuptools import find_packages, setup


package_name = "shoot_control_ros2"
mp3_files = glob("mp3/**/*", recursive=True)
mp3_files = [path for path in mp3_files if os.path.isfile(path)]
mp3_data_files = {}
for path in mp3_files:
    subdirectory = os.path.dirname(os.path.relpath(path, "mp3"))
    destination = os.path.join("share", package_name, "mp3", subdirectory) if subdirectory != "." else os.path.join("share", package_name, "mp3")
    mp3_data_files.setdefault(destination, []).append(path)

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
    ] + list(mp3_data_files.items()),
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="shoot_zhou_ws maintainers",
    maintainer_email="maintainer@example.invalid",
    description="ROS 2 Jazzy competition controller for the shoot_zhou_ws simulation.",
    license="BSD-3-Clause",
    entry_points={
        "console_scripts": [
            "shoot_control_ros2 = shoot_control_ros2.competition_node:main",
        ],
    },
)
