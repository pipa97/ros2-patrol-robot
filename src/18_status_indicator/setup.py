import os
from glob import glob
from setuptools import setup

package_name = 'status_indicator'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='tom',
    maintainer_email='tom@example.com',
    description='Solid-color RGB light topic for ROSMASTER X3 PLUS',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'color_driver = status_indicator.color_driver_node:main',
        ],
    },
)
