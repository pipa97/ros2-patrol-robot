import os
from glob import glob
from setuptools import setup

package_name = "color_detector"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="tom",
    maintainer_email="tom@example.com",
    description="On-demand 2D HSV color detection service node for ROSMASTER X3 PLUS waypoint patrol",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "color_detector_node = color_detector.color_detector_node:main",
        ],
    },
)
