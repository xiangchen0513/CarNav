from setuptools import find_packages, setup

setup(
    name='arm_sdk',
    version='0.1.0',
    packages=find_packages(exclude=['test']) + find_packages('vendor'),
    package_dir={'xarm': 'vendor/xarm'},
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/arm_sdk']),
        ('share/arm_sdk', ['package.xml', 'vendor/LICENSE']),
    ],
    package_data={},
    install_requires=['setuptools'],
    tests_require=['pytest'],
    zip_safe=False,
    entry_points={},
)
