from glob import glob

from setuptools import setup

package_name = "roverwatch_sim"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    # Non-Python files to install into share/roverwatch_sim, where launch files
    # find them with FindPackageShare("roverwatch_sim").
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
        ("share/" + package_name + "/worlds/room", glob("worlds/room/*")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    # Nodes go here as "name = module:function", runnable with `ros2 run roverwatch_sim <name>`.
    entry_points={
        "console_scripts": [
            "people_bridge = roverwatch_sim.people_bridge:main",
            "check_people = roverwatch_sim.check_people:main",
            "faults = roverwatch_sim.faults:main",
            "scenario = roverwatch_sim.scenario:main",
        ]
    },
)
