from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'reactive_navigation'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # opens non python files on launch
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='card0181',
    maintainer_email='luis.f.cardenas-1@ou.edu',
    description='Physical robot navigation and interactive tour guide',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'robot_brain = reactive_navigation.robot_brain:main',
            'random_turn = reactive_navigation.random_turn:main',
            'random_turn_node = reactive_navigation.random_turn:main',
            'obstacle_detection = reactive_navigation.obstacle_detection_node:main',
            'obstacle_detection_node = reactive_navigation.obstacle_detection_node:main',
            'collision_detection = reactive_navigation.collision_detection:main',
            'tour_guide_node = reactive_navigation.tour_guide_node:main',
            'tour_coordinator = reactive_navigation.tour_coordinator:main',
            'tour_terminal = reactive_navigation.tour_terminal:main',
        ],
    },
)
