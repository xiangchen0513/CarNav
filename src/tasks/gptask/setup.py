from glob import glob

from setuptools import find_packages, setup


setup(
    name='gptask',
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/gptask']),
        ('share/gptask', ['package.xml']),
        ('share/gptask/config', glob('config/*.yaml')),
        ('share/gptask/assets', glob('assets/*')),
        ('share/gptask/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='xiangchen',
    maintainer_email='xiangchen@todo.todo',
    description='Interactive grasp and place demonstrations.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'grasp = gptask.g_p_task:grasp_main',
            'place = gptask.g_p_task:place_main',
            'pose = gptask.g_p_task:pose_main',
            'clearerror = gptask.clear_error:main',
            'changetarget = gptask.change_target:main',
            'opengripper = gptask.gripper:open_main',
            'closegripper = gptask.gripper:close_main',
            'camera_preview = gptask.camera_preview:main',
        ],
    },
)
