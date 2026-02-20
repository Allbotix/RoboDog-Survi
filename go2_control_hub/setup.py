import os
from glob import glob
from setuptools import setup

package_name = 'go2_control_hub'

setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py') + glob('launch/*.sh')),
        ('share/' + package_name + '/static', glob('static/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='unitree',
    maintainer_email='unitree@todo.todo',
    description='Unitree Go2 Control Hub',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'realsense_node = go2_control_hub.realsense_node:main',
            'robot_control_node = go2_control_hub.robot_control_node:main',
            'web_server_node = go2_control_hub.web_server_node:main',
            'front_camera_node = go2_control_hub.front_camera_node:main',
        ],
    },
)
