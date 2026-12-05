from setuptools import setup

setup(
    name="cube_odom",
    version="0.1.0",
    packages=["cube_odom"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/cube_odom"]),
        ("share/cube_odom", ["package.xml", "README.md"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    entry_points={"console_scripts": [
        "transform_detections = cube_odom.transform_detections:main",
        "track_slots = cube_odom.track_slots:main",
    ]},
)
