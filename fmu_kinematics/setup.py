import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'fmu_kinematics'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name), glob(os.path.join('resource', '*.fmu'))),
        (os.path.join('share', package_name, 'launch'), glob(os.path.join('launch', '*launch.[pxy][yma]*'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='baki',
    maintainer_email='todo@todo.com',
    description='TwoLink SCARA FMU Forward Kinematics Node',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'kinematics_node = fmu_kinematics.kinematics_node:main',
        ],
    },
)
