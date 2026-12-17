import os
from glob import glob

from setuptools import setup

package_name = "inspection_world"


def model_files():
    """Install every file under models/, keeping the folder layout."""
    out = []
    for root, _, files in os.walk("models"):
        if files:
            out.append((os.path.join("share", package_name, root),
                        [os.path.join(root, f) for f in files]))
    return out


setup(
    name=package_name,
    version="1.0.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/worlds", glob("worlds/*.sdf")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
    ] + model_files(),
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Project 7 Member 1",
    maintainer_email="member1@example.com",
    description="Inspection worlds, X500 model, bridge, wind and world geometry.",
    license="BSD-3-Clause",
    entry_points={
        "console_scripts": [
            "odom_tf = inspection_world.odom_tf:main",
            "wind_disturbance = inspection_world.wind_disturbance:main",
        ],
    },
)
