from setuptools import setup
from glob import glob
import os

package_name = "lep_inspection"
setup(
    name=package_name,
    version="0.2.0",
    packages=[],
    py_modules=["mission_node", "web_bridge"],
    package_dir={"": "scripts"},
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/lep_inspection"]),
        ("share/lep_inspection", ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
        (os.path.join("share", package_name, "web"), glob("web/*")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    entry_points={"console_scripts": [
        "mission_node = mission_node:main",
        "web_bridge = web_bridge:main",
    ]},
)
