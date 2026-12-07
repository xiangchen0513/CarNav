from pathlib import Path

from setuptools import find_packages, setup

package_name = 'carto_navigation'

package_root = Path(__file__).resolve().parent
map_dir = package_root / 'map'
map_files = [str(Path('map') / path.name) for path in sorted(map_dir.glob('map_*.*'))]

data_files = [
    ('share/ament_index/resource_index/packages',
        ['resource/' + package_name]),
    ('share/' + package_name, ['package.xml']),
    ('share/' + package_name + '/launch', ['launch/nav.launch.py']),
    ('share/' + package_name + '/config', [
        'config/README.md',
        'config/nav2_navigation.rviz',
        'config/nav2_params.yaml',
    ]),
]

if map_files:
    data_files.append(('share/' + package_name + '/map', map_files))

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=data_files,
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='xiangchen',
    maintainer_email='xiangchen@todo.todo',
    description='Nav2 map server and navigation launch package for CarNav.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [],
    },
)
