from glob import glob
from setuptools import setup
from setuptools.command.build_py import build_py as _build_py

package_name = "uav_system"


class BuildPy(_build_py):
    def find_package_modules(self, package, package_dir):
        modules = super().find_package_modules(package, package_dir)
        return [(pkg, mod, path) for pkg, mod, path in modules if mod != "setup"]


setup(
    name=package_name,
    version="2.0.0",
    packages=[package_name, f"{package_name}.mission", f"{package_name}.recorder"],
    package_dir={
        package_name: ".",
        f"{package_name}.mission": "mission",
        f"{package_name}.recorder": "recorder",
    },
    cmdclass={"build_py": BuildPy},
    data_files=[
        # ROS 2 ament_index 必需的空标记文件，删除会导致 ros2 launch / get_package_share_directory 找不到本包
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/mission", glob("mission/*.py")),
        ("share/" + package_name + "/config/state_sources", glob("config/state_sources/*.yaml")),
        ("share/" + package_name + "/config/mission", glob("config/mission/*.yaml")),
    ],
    install_requires=["setuptools", "numpy", "PyYAML"],
    zip_safe=True,
    maintainer="liuhestu",
    maintainer_email="liuhe0814@gmail.com",
    description="Minimal ROS 2 Humble external-odometry bridge and PX4 Offboard position-loop mission runner.",
    license="MIT",
    entry_points={
        "console_scripts": [
            "odom_bridge = uav_system.odom_bridge:main",
            "mission_executor = uav_system.mission_executor:main",
        ],
    },
)
