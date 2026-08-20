from glob import glob
from setuptools import find_packages, setup

package_name = 'route_server'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*')),
        ('share/' + package_name + '/launch', glob('launch/*launch.py')),
        ('share/' + package_name + '/rviz', glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools', 'PyYAML'],
    tests_require=['pytest'],
    zip_safe=True,
    maintainer='Route Server Developer',
    maintainer_email='student@example.com',
    description='Weighted graph route planning and ROS visualization.',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        'route_server = route_server.route_server_node:main',
        'route_executor = route_server.route_executor_node:main',
        'initial_pose_publisher = route_server.initial_pose_node:main',
    ]},
)
