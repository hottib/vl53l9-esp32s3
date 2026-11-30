from glob import glob

from setuptools import find_packages, setup

package_name = 'vl53l9_ros'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/rviz', glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Christopher Böhm',
    maintainer_email='christopheraliashotti@gmail.com',
    description='VL53L9 on ESP32-S3: serial frames to sensor_msgs/PointCloud2',
    license='BSD-3-Clause',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'vl53l9_node = vl53l9_ros.vl53l9_node:main',
            'plane_fit_node = vl53l9_ros.plane_fit_node:main',
            'stats_window = vl53l9_ros.stats_window:main',
        ],
    },
)
