from setuptools import find_packages, setup

setup(
    name='arm_teleop',
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/arm_teleop']),
        ('share/arm_teleop', ['package.xml']),
    ],
    package_data={},
    install_requires=['setuptools'],
    tests_require=['pytest'],
    zip_safe=False,
    entry_points={},
)
