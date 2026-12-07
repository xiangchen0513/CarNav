from setuptools import find_packages, setup

setup(
    name='robot_ui', version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/robot_ui']),
        ('share/robot_ui', ['package.xml', 'README.md']),
    ],
    install_requires=['setuptools'], zip_safe=False,
    entry_points={'console_scripts': [
        'mid360_preview = robot_ui.mid360_preview:main',
        'console = robot_ui.console.window:main',
    ]},
)
