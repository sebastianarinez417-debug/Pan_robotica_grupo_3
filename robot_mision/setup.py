import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'robot_mision'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='equipo',
    maintainer_email='equipo@todo.todo',
    description='Robot 2WD autonomo con odometria, YOLO y mision en 3 estaciones',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'serial_bridge = robot_mision.serial_bridge:main',
            'odometry_node = robot_mision.odometry_node:main',
            'yolo_camera = robot_mision.yolo_camera:main',
            'mission_node = robot_mision.mission_node:main',
        ],
    },
)