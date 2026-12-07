from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'mission'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    scripts=[
        'scripts/record_waypoint.py',
    ],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # ----- 新增：将 config 目录下的所有 .yaml 文件安装到系统的 share 目录下 -----
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'assets'), glob('assets/*.pt')),
        (os.path.join('share', package_name, 'assets'), glob('assets/*.txt')),
        (os.path.join('share', package_name, 'assets'), glob('assets/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='xiangchen',
    maintainer_email='1026500900@qq.com',
    description='CRAIC 比赛任务调度功能包',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            # 你的总司令节点入口
            'maintask = mission.maintask:main',
            'nav_task = mission.nav_task:main',
            'nav_manager = mission.nav_task:main',
            'grasp_task = mission.grasp_task:main',
            'place_task = mission.place_task:main',
            'qr_manager = mission.apps.qr_manager:main',
            'yolo_manager = mission.apps.yolo_manager:main',
            'arm_manager = mission.apps.arm_manager:main',
            'grasp_test = mission.apps.grasp_test:main',
            'getRealsense = mission.apps.getRealsense:main',
            'record_waypoint = scripts.record_waypoint:main',
        ],
    },
)
