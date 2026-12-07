from setuptools import find_packages, setup

package_name = 'carto_mapping'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/mapping.launch.py']),
        ('share/' + package_name + '/config', [
            'config/README.md',
            'config/carto_2d_mapping.lua',
            'config/carto_mapping.rviz',
        ]),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='xiangchen',
    maintainer_email='xiangchen@todo.todo',
    description='Cartographer 2D mapping and map export package for CarNav.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'imu_gate = carto_mapping.imu_gate:main',
            'save_pbstream = carto_mapping.save_pbstream:main',
            'export_map = carto_mapping.export_map:main',
        ],
    },
)
