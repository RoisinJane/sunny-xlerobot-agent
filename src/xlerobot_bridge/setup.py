from glob import glob
from setuptools import find_packages, setup

setup(
    name="xlerobot_bridge",
    version="0.1.0",
    packages=find_packages(exclude=("tests",)),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/xlerobot_bridge"]),
        ("share/xlerobot_bridge", ["package.xml"]),
        ("share/xlerobot_bridge/config", glob("config/*.yaml") + glob("config/*.xml")),
        ("share/xlerobot_bridge/launch", glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools", "PyYAML", "numpy", "scipy"],
    zip_safe=True,
    maintainer="jetsonl5",
    maintainer_email="jetsonl5@localhost.localdomain",
    description="Safety-gated XLeRobot normalized-state ROS bridge",
    license="Apache-2.0",
    entry_points={"console_scripts": [
        "bridge = xlerobot_bridge.node:main",
        "tasks = xlerobot_bridge.task_node:main",
        "delivery = xlerobot_bridge.delivery:main",
        "calibrate = xlerobot_bridge.calibrate:main",
        "perception = xlerobot_bridge.perception:main",
        "cameras = xlerobot_bridge.camera:main",
    ]},
)
