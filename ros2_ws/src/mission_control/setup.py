from glob import glob

from setuptools import setup

package_name = "mission_control"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
        ("lib/" + package_name, glob("scripts/*.sh")),  # ros2 run mission_control mission_test.sh
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Robotics Team",
    maintainer_email="team@example.com",
    description="Integrated mission manager",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "mission_manager = mission_control.mission_manager_node:main",
            "mission_evaluator = mission_control.mission_evaluator_node:main",
        ],
    },
)
