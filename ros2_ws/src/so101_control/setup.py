from setuptools import setup

package_name = "so101_control"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Robotics Team",
    maintainer_email="team@example.com",
    description="SO-101 Part B-1 nodes",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "waypoint_node = so101_control.waypoint_node:main",
            "teleop_node = so101_control.teleop_node:main",
        ],
    },
)
