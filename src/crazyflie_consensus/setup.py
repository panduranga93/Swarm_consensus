from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'crazyflie_consensus'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob(os.path.join('launch', '*launch.[pxy][yma]*'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='pandu',
    maintainer_email='pandu@example.com',
    description='Crazyflie swarm circular consensus package using ROS 2',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'navigation_node = crazyflie_consensus.navigation_node:main',
            'guidance_node = crazyflie_consensus.guidance_node:main',
            'control_node = crazyflie_consensus.control_node:main',
        ],
    },
)
