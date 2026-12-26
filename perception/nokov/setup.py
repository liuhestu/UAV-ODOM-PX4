from setuptools import find_packages, setup

package_name = "nokov_odometry"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="liu he",
    maintainer_email="liuhestu@users.noreply.github.com",
    description="Thin ROS 2 bridge for NOKOV motion capture odometry.",
    license="GPL-3.0-or-later",
    entry_points={
        "console_scripts": [
            "nokov_odometry_node = nokov_odometry.nokov_odometry_node:main",
        ],
    },
)
