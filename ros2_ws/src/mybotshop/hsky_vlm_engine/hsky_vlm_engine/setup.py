from glob import glob
from setuptools import find_packages, setup

package_name = "hsky_vlm_engine"

setup(
    name=package_name,
    version="0.5.0",
    packages=find_packages(exclude=["tests"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml", "LICENSE"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    extras_require={"test": ["pytest"]},
    zip_safe=True,
    maintainer="Panagiotis Petropoulakis",
    maintainer_email="PetropoulakisPanagiotis@users.noreply.github.com",
    description="Reusable SmolVLM inference engine and on-demand ROS 2 camera node",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "image_demo = hsky_vlm_engine.main:main",
            "camera_node = hsky_vlm_engine.camera_node:main",
            "describe_client = hsky_vlm_engine.describe_client:main",
            "check_service = hsky_vlm_engine.check_service:main",
            "question_handler = hsky_vlm_engine.question_handler:main",
        ]
    },
)
