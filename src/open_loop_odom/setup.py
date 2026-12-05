
from setuptools import find_packages, setup

package_name = 'open_loop_odom'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name]
        ),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='aditya',
    maintainer_email='aditya@todo.todo',
    description='Open-loop differential drive odometry for the cleaning robot',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'odometry_node = open_loop_odom.odometry_node:main',
        ],
    },
)
