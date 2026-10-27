from glob import glob
from setuptools import setup


package_name = "car_serial_bridge"

setup(
    name=package_name,
    version="1.0.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools", "pyserial"],
    zip_safe=True,
    entry_points={"console_scripts": ["car_serial_bridge = car_serial_bridge.serial_bridge:main"]},
)
