from setuptools import find_packages, setup

setup(
    name="camera_config",
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/camera_config"]),
        ("share/camera_config", ["package.xml"]),
    ],
    package_data={"camera_config": ["config/*.yaml"]},
    install_requires=["setuptools", "PyYAML", "numpy"],
    zip_safe=False,
    tests_require=["pytest"],
)
