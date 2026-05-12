from setuptools import setup
package_name = "gem_yolo"
setup(
    name=package_name, version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Sam Qiu", maintainer_email="zijieq2@illinois.edu",
    description="YOLOv8 detection node", license="MIT",
    entry_points={"console_scripts": ["yolo_node = gem_yolo.yolo_node:main"]},
)
