from glob import glob

from setuptools import setup

PACKAGE = "uav_nav"

setup(
    name=PACKAGE,
    version="0.2.0",
    packages=["uav_core", "uav_nav"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + PACKAGE]),
        ("share/" + PACKAGE, ["package.xml"]),
        ("share/" + PACKAGE + "/config", glob("config/*.yaml")),
        ("share/" + PACKAGE + "/launch", glob("launch/*.launch.py")),
        ("share/" + PACKAGE + "/rviz", glob("rviz/*.rviz")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Roman Kotsur",
    maintainer_email="noreply@example.com",
    description="Course project, variant 34: autonomous UAV navigation",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "mission_manager = uav_nav.mission_manager_node:main",
            "planner = uav_nav.planner_node:main",
            "path_follower = uav_nav.path_follower_node:main",
            "safety_monitor = uav_nav.safety_monitor_node:main",
            "mission_logger = uav_nav.logger_node:main",
            "scenario_runner = uav_nav.scenario_runner_node:main",
            "system_check = uav_nav.system_check_node:main",
        ],
    },
)
