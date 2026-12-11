from glob import glob

from setuptools import setup

package_name = "morphobot_ros"
setup(
    name=package_name,
    version="2.0.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    entry_points={
        "console_scripts": [
            "stack_node = morphobot_ros.stack_node:main",
            "terrain_net_node = morphobot_ros.terrain_net_node:main",
            "person_net_node = morphobot_ros.person_net_node:main",
        ],
    },
)
