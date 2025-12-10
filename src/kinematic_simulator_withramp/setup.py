from setuptools import find_packages, setup
from glob import glob
import os
package_name = 'kinematic_simulator_withramp'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/simulator_launch.py']),
	('share/' + package_name + '/config', glob('config/*.yaml')),
	('share/' + package_name + '/config', glob('config/*.rviz')),
    ],
    install_requires=['setuptools', 'transforms3d'],
    zip_safe=True,
    maintainer='joel',
    maintainer_email='joel.roca@alumnos.upm.es',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
        'simulator_node = kinematic_simulator_withramp.simulator_node:main',
	'velocity_teleop = kinematic_simulator_withramp.velocity_teleop_node:main',
        ],
    },
)
