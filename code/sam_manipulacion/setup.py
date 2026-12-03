import os
from glob import glob

from setuptools import setup

package_name = "sam_manipulacion"


def tree(src):
    """data_files para copiar un árbol de carpetas (las mallas) a share/."""
    out = {}
    for f in glob(os.path.join(src, "**", "*"), recursive=True):
        if os.path.isfile(f):
            out.setdefault(os.path.join("share", package_name, os.path.dirname(f)), []).append(f)
    return list(out.items())


setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
        ("share/" + package_name + "/config", glob("config/*")),
        ("share/" + package_name + "/urdf", glob("urdf/*")),
    ] + tree("meshes"),
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Ervin Bolivar",
    maintainer_email="ervin.academic@gmail.com",
    description="IA368 - Manipulación de SAM en CoppeliaSim: URDF, puente ROS 2 y MoveIt.",
    license="Apache-2.0",
    entry_points={"console_scripts": ["sam_bridge = sam_manipulacion.bridge:main",
                                      "detector = sam_manipulacion.detector:main"]},
)
