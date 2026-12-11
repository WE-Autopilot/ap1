import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'ap1_live_simulation'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        (os.path.join('share', package_name), ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='tygo',
    maintainer_email='tcrawley@uwo.ca',
    description='Standalone live CARLA simulation sensor publishers for AP1.',
    license='MIT',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'carla_perception_node = ap1_live_simulation.carla_perception_node:main',
        ],
    },
)
