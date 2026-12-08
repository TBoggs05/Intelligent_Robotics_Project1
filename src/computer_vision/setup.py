from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'computer_vision'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'models'), ['../../yolov8s.pt']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='bogg0033',
    maintainer_email='trace.boggs05@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'object_detection = computer_vision.object_detection:main',
            'context_manager = computer_vision.context_manager:main',
        ],
    },
)
