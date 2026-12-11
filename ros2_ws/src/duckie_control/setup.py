from glob import glob

from setuptools import setup

package_name = "duckie_control"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
        ("lib/" + package_name, glob("scripts/*.sh")),  # ros2 run duckie_control run_test.sh
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Robotics Team",
    maintainer_email="team@example.com",
    description="Duckiebot Part A nodes",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "duckie_base = duckie_control.base_node:main",
            "line_follower = duckie_control.line_follower_node:main",
            "dock_evaluator = duckie_control.dock_evaluator_node:main",
            "r1_check = duckie_control.r1_check:main",
        ],
    },
)
