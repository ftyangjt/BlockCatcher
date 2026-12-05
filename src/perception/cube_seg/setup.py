from setuptools import setup

package_name = "cube_seg"
data_files = [
    ("share/ament_index/resource_index/packages", ["resource/cube_seg"]),
    ("share/cube_seg", ["package.xml", "README.md"]),
    ("share/cube_seg/launch", ["launch/demo.launch.py"]),
    ("share/cube_seg/demo", ["demo/cubes.png"]),
    ("share/cube_seg/release", ["release/README.md", "release/infer.py"]),
    ("share/cube_seg/release/nano640",
     ["release/nano640/best.xml", "release/nano640/best.bin", "release/nano640/metadata.yaml"]),
]
for variant in ("general", "specialist"):
    directory = f"release/cube_seg_{variant}"
    data_files.extend([
        (f"share/cube_seg/{directory}", [f"{directory}/model_card.md"]),
        (f"share/cube_seg/{directory}/weights",
         [f"{directory}/weights/cube_seg_{variant}.pt"]),
    ])

setup(
    name=package_name,
    version="1.0.0",
    packages=[package_name],
    data_files=data_files,
    install_requires=["setuptools"],
    zip_safe=False,
    entry_points={"console_scripts": [
        "segment = cube_seg.segment:main",
        "demo = cube_seg.demo:main",
    ]},
)
