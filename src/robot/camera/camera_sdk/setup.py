from setuptools import find_packages, setup

setup(
    name="camera_sdk",
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/camera_sdk"]),
        ("share/camera_sdk", ["package.xml"]),
    ],
    package_data={},
    install_requires=["setuptools", "camera_config", "numpy"],
    extras_require={"sdk": ["pyrealsense2", "opencv-python"]},
    zip_safe=False,
    tests_require=["pytest"],
    entry_points={"console_scripts": ["preview = camera_sdk.preview:main"]},
)
