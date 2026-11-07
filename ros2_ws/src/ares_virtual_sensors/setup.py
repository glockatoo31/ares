import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'ares_virtual_sensors'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['tests']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='joeyfield013',
    maintainer_email='joeyfield013@gmail.com',
    description='ARES ground truth bridge and virtual sensors.',
    license='Apache-2.0',
    entry_points={'console_scripts': ['imu_relay = ares_virtual_sensors.imu_relay:main',
                                  'virtual_sensors = ares_virtual_sensors.virtual_sensors_node:main']},
)
