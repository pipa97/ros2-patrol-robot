import os
from glob import glob
from setuptools import setup

package_name = 'x3plus_description'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob(os.path.join('launch', '*launch.py'))),
        (os.path.join('share', package_name, 'urdf'), glob(os.path.join('urdf', '*.xacro'))),
        (os.path.join('share', package_name, 'meshes'), glob(os.path.join('meshes', '*.STL'))),
        (os.path.join('share', package_name, 'rviz'), glob(os.path.join('rviz', '*.rviz'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='tom',
    maintainer_email='tom@localhost',
    description='Custom measured URDF/Xacro description package for ROSMASTER X3 PLUS',
    license='MIT',
    entry_points={
        'console_scripts': [
            'wheel_joint_state_pub = x3plus_description.wheel_joint_state_pub:main',
        ],
    },
)
