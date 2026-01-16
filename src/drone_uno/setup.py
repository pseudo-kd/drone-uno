from setuptools import find_packages, setup
from glob import glob
import os


package_name = 'drone_uno'

setup(
    name=package_name,
    version='0.0.0',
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
    maintainer='kshitij',
    maintainer_email='kshitij@todo.todo',
    description='TODO: Package description',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'flight_ready_node = drone_uno.flight_ready_node:main',
            'takeoff_node = drone_uno.takeoff_node:main',
            'setpoint_publisher = drone_uno.setpoint_publisher:main',
            'mission_manager = drone_uno.mission_manager:main',
            'velocity_publisher = drone_uno.velocity_publisher:main',
        ],
    },
)
