from glob import glob

from setuptools import find_packages, setup

package_name = 'rc5_control'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Kien',
    maintainer_email='user@todo.todo',
    description='Điều khiển RC5 phía ROS 2: robot ảo đi theo robot thật (M1), bộ chạy quỹ đạo (M2)',
    license='MIT',
    entry_points={
        'console_scripts': [
            'curjnt_to_joint_states = rc5_control.curjnt_to_joint_states:main',
            'rc5_trajectory_executor = rc5_control.rc5_trajectory_executor:main',
        ],
    },
)
