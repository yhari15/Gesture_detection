from setuptools import setup
package_name = "gem_vlm"
setup(
    name=package_name, version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Frank Xu", maintainer_email="jx37@illinois.edu",
    description="VLM reasoning node", license="MIT",
    entry_points={"console_scripts": ["vlm_node = gem_vlm.vlm_node:main"]},
)
