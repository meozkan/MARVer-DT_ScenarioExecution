from setuptools import setup

package_name = 'two_link_scara_arm_monitor'

setup(
    name=package_name,
    version='3.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/two_link_scara_arm_monitor.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ROSMonitoring',
    maintainer_email='maintainer@example.com',
    description='Generated ROSMonitoring monitors',
    license='MIT',
    entry_points={
        'console_scripts': [
            'angle_overshoot_monitor = two_link_scara_arm_monitor.angle_overshoot_monitor:main',
        ],
    },
)
