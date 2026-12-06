from glob import glob
from setuptools import setup, find_packages

package_name = "phase5_mapping"

setup(
    name=package_name,
    version="1.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml", "README.md"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
        ("share/" + package_name + "/docs", glob("docs/*.md")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Student",
    maintainer_email="student@example.com",
    description="SCE 672 Phase 5 - three-tag bearing mapping with the RoboMaster EP",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "ep_bridge = phase5_mapping.nodes.ep_bridge_node:main",
            "mission = phase5_mapping.nodes.mission_node:main",
            "cubic_drive = phase5_mapping.nodes.cubic_drive_node:main",
            "estimate = phase5_mapping.tools.estimate_cli:main",
            "tape = phase5_mapping.tools.tape_cli:main",
            "report = phase5_mapping.tools.report_cli:main",
            "simulate = phase5_mapping.tools.simulate_cli:main",
            "fov_cal = phase5_mapping.tools.fov_cal_cli:main",
            "tag_viewer = phase5_mapping.nodes.tag_viewer_node:main",
            "latex_report = phase5_mapping.tools.latex_report_cli:main",
        ],
    },
)
