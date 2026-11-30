from setuptools import find_packages, setup

package_name = "depth_camera_demo"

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
    maintainer="BlockCatcher",
    maintainer_email="maintainer@example.com",
    description="RGB and depth stream viewer for ROS 2 depth cameras",
    license="MIT",
    entry_points={"console_scripts": ["view_streams = depth_camera_demo.viewer:main"]},
)
