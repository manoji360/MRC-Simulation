"""Python package setup for mrc_osu_autonomy (ament_python): installs the nodes, launch file and package index marker."""

from glob import glob

from setuptools import setup

PACKAGE = "mrc_osu_autonomy"
"""ROS package name."""

setup(
    name=PACKAGE,
    version="0.1.0",
    packages=[PACKAGE],
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{PACKAGE}"]),
        (f"share/{PACKAGE}", ["package.xml"]),
        (f"share/{PACKAGE}/launch", glob("launch/*.launch.py")),
        (f"share/{PACKAGE}/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    description="Simple waypoint driver for the OSU rover on the real rover's drive interface.",
    license="MIT",
    entry_points={"console_scripts": [
        f"osu_waypoint_driver = {PACKAGE}.osu_waypoint_driver:main",
        f"joy_to_drive_sim = {PACKAGE}.joy_to_drive_sim:main",
        f"osu_command_handler = {PACKAGE}.osu_command_handler:main",
        f"sim_localization = {PACKAGE}.sim_localization:main",
    ]},
)
