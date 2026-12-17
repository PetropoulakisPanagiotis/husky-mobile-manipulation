"""ROS 2 ament_python packaging for HSKY VLM rqt panel."""
from setuptools import find_packages, setup

package_name = "hsky_vlm_rqt"
setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["tests"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml", "LICENSE", "plugin.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Panagiotis Petropoulakis",
    maintainer_email="PetropoulakisPanagiotis@users.noreply.github.com",
    description="rqt panel for prompting HSKY VLM and viewing image + answer",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "vlm_panel = hsky_vlm_rqt.main:main",
        ],
    },
)
