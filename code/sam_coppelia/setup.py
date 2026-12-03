from glob import glob

from setuptools import setup

package_name = "sam_coppelia"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
        ("share/" + package_name + "/coppelia", glob("coppelia/*.lua")),
        ("share/" + package_name + "/rviz", glob("rviz/*.rviz")),
        ("lib/" + package_name, ["scripts/visitor_approach", "scripts/sam_fetch"]),
        ("share/" + package_name + "/maps", glob("maps/*.yaml") + glob("maps/*.pgm") + glob("maps/*.png")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="KevinInoCol",
    maintainer_email="kevin.inofuente.colque.27@gmail.com",
    description="IA368 - Robot SAM del profesor en la casa de CoppeliaSim.",
    license="Apache-2.0",
    entry_points={"console_scripts": [
        "clock_relay = sam_coppelia.clock_relay:main",
        "route_driver = sam_coppelia.route_driver:main",
        "dirt_floor = sam_coppelia.dirt_floor:main",
        "cleaner = sam_coppelia.cleaner:main",
        "autodock = sam_coppelia.autodock:main",
        "detector_gate = sam_coppelia.detector_gate:main",
        "house_bridge = sam_coppelia.house_bridge:main",
        "place_navigator = sam_coppelia.place_navigator:main",
    ]},
)
