from setuptools import find_packages, setup

package_name = 'carto_localization'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/localization.launch.py']),
        ('share/' + package_name + '/config', [
            'config/README.md',
            'config/carto_loc.lua',
            'config/carto_2d_localization.lua',
        ]),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='xiangchen',
    maintainer_email='xiangchen@todo.todo',
    description='Cartographer localization launch and config package for CarNav.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'cartographer_odom_bridge = carto_localization.cartographer_odom_bridge:main',
        ],
    },
)
