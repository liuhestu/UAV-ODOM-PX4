from setuptools import setup
from setuptools.command.build_py import build_py as _build_py

package_name = "nokov_odometry"


class BuildPy(_build_py):
    def find_package_modules(self, package, package_dir):
        modules = super().find_package_modules(package, package_dir)
        return [(pkg, mod, path) for pkg, mod, path in modules if mod != "setup"]


setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    package_dir={package_name: "."},
    cmdclass={"build_py": BuildPy},
    data_files=[
        # ROS 2 ament_index 必需的空标记文件，删除会导致 ros2 launch / get_package_share_directory 找不到本包
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="liuhestu",
    maintainer_email="liuhe0814@gmail.com",
    description="ROS 2 Humble NOKOV motion-capture odometry publisher.",
    license="MIT",
    entry_points={
        "console_scripts": [
            "nokov_odometry_node = nokov_odometry.nokov_odometry_node:main",
        ],
    },
)
