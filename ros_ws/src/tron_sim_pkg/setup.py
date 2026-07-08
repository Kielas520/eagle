from setuptools import setup
import os
from glob import glob

package_name = "tron_sim_pkg"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
        (os.path.join("share", package_name, "rviz"), glob("rviz/*.rviz")),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
    ],
    install_requires=["setuptools", "numpy", "scipy", "pyyaml"],
    zip_safe=True,
    maintainer="eagle",
    maintainer_email="linzelong@tsingtec.com",
    description="TRON2 RViz simulation controller",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "tron_sim_controller = tron_sim_pkg.tron_sim_controller_node:main",
            "tron_send_arm_cmd = tron_sim_pkg.tron_send_arm_cmd:main",
            "tron_mirror_real_tcp = tron_sim_pkg.tron_mirror_real_tcp:main",
            "robot_description_server = tron_sim_pkg.robot_description_server_node:main",
        ],
    },
)
