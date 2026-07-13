from setuptools import setup
import os
from glob import glob

package_name = "eagle_viz_pkg"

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
    maintainer="eagle",
    maintainer_email="linzelong@tsingtec.com",
    description="Eagle LocateAnything RViz 可视化节点",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "object_pose_marker_node = eagle_viz_pkg.object_pose_marker_node:main",
            "world_frame_node = eagle_viz_pkg.world_frame_node:main",
            "camera_fov_marker_node = eagle_viz_pkg.camera_fov_marker_node:main",
        ],
    },
)
