from setuptools import setup

package_name = "langnav_py"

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
    maintainer="langnav",
    maintainer_email="dev@example.com",
    description="한국어 명령 해석 (Claude) 노드와 CLI",
    license="Apache-2.0",
    entry_points={"console_scripts": [
        "llm_parser = langnav_py.llm_parser_node:main",
        "cli = langnav_py.cli:main",
        "explore = langnav_py.explore:main",
        "scan_fill = langnav_py.scan_fill:main",
        "world_map = langnav_py.world_map:main",
    ]},
)
