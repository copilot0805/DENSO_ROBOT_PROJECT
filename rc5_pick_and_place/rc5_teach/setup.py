from setuptools import find_packages, setup

package_name = 'rc5_teach'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Kien',
    maintainer_email='user@todo.todo',
    description='Dạy và phát lại chương trình cho RC5 (M3): ghi điểm khớp, điểm đi thẳng, kẹp, chờ ra YAML',
    license='MIT',
    entry_points={
        'console_scripts': [
            'teach = rc5_teach.teach:main',
            'replay = rc5_teach.replay:main',
            'panel = rc5_teach.panel:main',
        ],
    },
)
