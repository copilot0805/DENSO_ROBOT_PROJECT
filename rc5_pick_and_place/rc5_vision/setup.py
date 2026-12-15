from glob import glob

from setuptools import find_packages, setup

package_name = 'rc5_vision'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Kien',
    maintainer_email='user@todo.todo',
    description='Camera USB (OpenCV MJPG) và nhận AprilTag cho RC5 (M4)',
    license='MIT',
    entry_points={
        'console_scripts': [
            'camera_node = rc5_vision.camera_node:main',
            'tag_detector = rc5_vision.tag_detector:main',
            'make_tag = rc5_vision.make_tag:main',
            'object_locator = rc5_vision.object_locator:main',
        ],
    },
)
