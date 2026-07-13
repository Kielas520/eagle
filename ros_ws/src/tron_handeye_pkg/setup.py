from glob import glob
import os

from setuptools import setup

package_name = "tron_handeye_pkg"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
        (os.path.join("share", package_name, "rviz"), glob("rviz/*.rviz")),
    ],
    install_requires=["setuptools", "numpy", "pyyaml"],
    zip_safe=True,
    maintainer="eagle",
    maintainer_email="linzelong@tsingtec.com",
    description="TRON2 hand-eye calibration helpers (read-only)",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "tron_tcp_pose_publisher = tron_handeye_pkg.tron_tcp_pose_publisher:main",
            "tron_handeye_calibration_node = tron_handeye_pkg.tron_handeye_calibration_node:main",
            "tron_handeye_static_tf = tron_handeye_pkg.handeye_static_tf_node:main",
            "kinect_pyk4a_publisher = tron_handeye_pkg.kinect_pyk4a_publisher:main",
            "tron_aruco_pose_node = tron_handeye_pkg.tron_aruco_pose_node:main",
        ],
    },
)
