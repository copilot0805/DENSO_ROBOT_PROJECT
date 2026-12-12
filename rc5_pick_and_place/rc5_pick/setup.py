from glob import glob

from setuptools import find_packages, setup

package_name = 'rc5_pick'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Kien',
    maintainer_email='user@todo.todo',
    description='Chuỗi gắp đặt tự động cho RC5 qua MoveIt (M7): vật ở tư thế gán cứng',
    license='MIT',
    entry_points={
        'console_scripts': [
            'pick_place = rc5_pick.pick_place:main',
            'pose_capture = rc5_pick.pose_capture:main',
        ],
    },
)
