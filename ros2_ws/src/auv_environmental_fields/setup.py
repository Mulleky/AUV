from glob import glob
from setuptools import find_packages, setup

package_name = "auv_environmental_fields"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", glob("config/*")),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/rviz", glob("rviz/*.rviz")),
        (
            "share/" + package_name + "/data/seed_100/ground_truth",
            glob("data/seed_100/ground_truth/*"),
        ),
    ],
    install_requires=["setuptools", "numpy", "PyYAML", "scipy"],
    zip_safe=True,
    maintainer="Carlos",
    maintainer_email="carlostorresada@gmail.com",
    description="Terrain-aware synthetic temperature fields for an AUV.",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={"console_scripts": [
        "environmental_field_server = auv_environmental_fields.field_server_node:main",
        "temperature_sensor = auv_environmental_fields.temperature_sensor_node:main",
        "temperature_visualizer = auv_environmental_fields.temperature_visualizer_node:main",
        "generate_fields = auv_environmental_fields.generate_fields_node:main",
    ]},
)
