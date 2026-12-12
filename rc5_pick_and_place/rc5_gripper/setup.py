from glob import glob

from setuptools import find_packages, setup

package_name = 'rc5_gripper'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Kien',
    maintainer_email='user@todo.todo',
    description='Driver kẹp ST3215 cho MoveIt (hand_controller)',
    license='MIT',
    entry_points={
        'console_scripts': [
            'st3215_gripper_node = rc5_gripper.st3215_gripper_node:main',
            'st3215_probe = rc5_gripper.st3215_probe:main',
        ],
    },
)
