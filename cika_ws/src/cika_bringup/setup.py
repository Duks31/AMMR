from setuptools import setup
import os
from glob import glob

package_name = "cika_bringup"

setup(
    name=package_name,
    version="0.0.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
        (os.path.join("share", package_name, "config"), glob("config/*")),
        (os.path.join("share", package_name, "scripts"), glob('scripts/*.py')),

    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="ncep",
    maintainer_email="todo@todo.com",
    description="Bringup launch files for CIKA robot",
    license="TODO: License declaration",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "sim_grasp_attacher = cika_bringup.sim_grasp_attacher:main",
            "sim_waste_detector = cika_bringup.sim_waste_detector:main",
        ],
    },
)
