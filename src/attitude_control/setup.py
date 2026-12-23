from setuptools import find_packages, setup


package_name = "attitude_control"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", ["config/pid_params.yaml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Project 7 Member 2",
    maintainer_email="member2@example.com",
    description="X500 attitude PID controller and rotor mixer.",
    license="BSD-3-Clause",
    entry_points={
        "console_scripts": [
            "attitude_controller = attitude_control.attitude_controller:main",
        ],
    },
)
