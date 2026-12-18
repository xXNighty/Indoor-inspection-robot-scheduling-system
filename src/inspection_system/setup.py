from setuptools import find_packages, setup
from glob import glob
import os

package_name = 'inspection_system'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*.xacro')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*.world')),
        (os.path.join('share', package_name, 'config'), glob('config/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='student',
    maintainer_email='student@example.com',
    description='Indoor inspection robot scheduling and simulation nodes',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'task_scheduler = inspection_system.nodes.task_scheduler:main',
            'robot_motion_sim = inspection_system.nodes.robot_motion_sim:main',
            'sensor_publisher = inspection_system.nodes.sensor_publisher:main',
        ],
    },
)
