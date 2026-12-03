import os
from glob import glob

from setuptools import setup

package_name = "clawzilla_description"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name), glob(package_name + "/robot_info.json")),
        (os.path.join("share", package_name, "urdf"), glob("urdf/*.urdf")),
        (os.path.join("share", package_name, "meshes"), glob("meshes/*.stl")),
        (os.path.join("share", package_name, "launch"), glob("launch/*.py")),
        (os.path.join("share", package_name, "rviz"), glob("rviz/*.rviz")),
    ],
    install_requires=["setuptools", "numpy"],
    zip_safe=True,
    maintainer="Clawzilla user",
    maintainer_email="you@example.com",
    description="Clawzilla G1 robot arm: URDF, meshes, FK / IK",
    license="Apache-2.0",
    entry_points={"console_scripts": ["ik_demo = clawzilla_description.ik_demo:main"]},
)
