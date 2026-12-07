from glob import glob
from setuptools import find_packages, setup

setup(
    name="camera_ros2",
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/camera_ros2"]),
        ("share/camera_ros2", ["package.xml"]),
        ("share/camera_ros2/launch", glob("launch/*.launch.py")),
    ],
    package_data={},
    install_requires=["setuptools", "camera_config", "numpy"],
    zip_safe=False,
    tests_require=["pytest"],
    entry_points={"console_scripts": ["preview = camera_ros2.preview:main"]},
)
