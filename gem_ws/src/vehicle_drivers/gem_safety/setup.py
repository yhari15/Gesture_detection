from setuptools import setup

package_name = "gem_safety"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Hariprasad Yuvaraj",
    maintainer_email="yuvaraj5@illinois.edu",
    description="Safety layer for CS588 Team 6 VLM autonomous driving project",
    license="MIT",
    entry_points={
        "console_scripts": [
            "safety_layer = gem_safety.safety_layer_node:main",
        ],
    },
)
