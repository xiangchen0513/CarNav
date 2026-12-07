from setuptools import find_packages, setup

setup(
    name='arm_control',
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/arm_control']),
        ('share/arm_control', ['package.xml']),
    ],
    package_data={'arm_control': ['config/*.yaml']},
    install_requires=['setuptools', 'PyYAML'],
    tests_require=['pytest'],
    zip_safe=False,
    entry_points={"console_scripts":["control_node = arm_control.control_node:main",
                                     "joint_diagnostic = arm_control.joint_diagnostic:main"]},
)
