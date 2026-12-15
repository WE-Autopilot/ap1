"""Builds ap1_mapping as a Python (ament_python) package: installs the code, a
`ros2 run` command per tool, and the launch + config files."""
from glob import glob

from setuptools import find_packages, setup

package_name = 'ap1_mapping'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    # The simulation sensor configs travel with the code (CONFIG_DIR is next to it).
    package_data={'ap1_mapping.simulation': ['config/*.yaml']},
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=False,   # the config YAMLs are read as files
    maintainer='Hamza Elkababji',
    maintainer_email='hamza.kababji@gmail.com',
    description='AP1 offline SLAM and map generation (CARLA simulation, LIO-SAM)',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'map_bag = ap1_mapping.map_generation.map_bag:main',
            'map_carla = ap1_mapping.map_generation.map_carla:main',
            'record_bag = ap1_mapping.simulation.record_bag:main',
            'filter_bag = ap1_mapping.simulation.filter_bag:main',
            'run_lio_sam = ap1_mapping.map_generation.run_lio_sam:main',
            'evaluate_run = ap1_mapping.map_generation.evaluate_run:main',
            'summarize_run = ap1_mapping.map_generation.summarize_run:main',
        ],
    },
)
