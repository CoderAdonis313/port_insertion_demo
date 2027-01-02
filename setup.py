from setuptools import find_packages, setup
import os
from glob import glob

package_name = "port_insertion_demo"

setup(
    name=package_name,
    version="0.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="abhinav",
    maintainer_email="coderadonis@gmail.com",
    description="TODO: Package description",
    license="TODO: License declaration",
    extras_require={
        "test": [
            "pytest",
        ],
    },
    entry_points={
        "console_scripts": [
            f"move_jt_angles_node = {package_name}.move_jt_angles_node:main",
            f"move_jt_pos_node = {package_name}.move_jt_pos_node:main",
            f"find_truck_node = {package_name}.find_truck_node:main",
            f"find_port_node = {package_name}.find_port_node:main",
            f"port_demo_node = {package_name}.port_demo_node:main",
            f"detect_contact_node = {package_name}.detect_contact_node:main"
        ],
    },
)
