from setuptools import find_packages, setup

package_name = 'ares_bridge'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['tests']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='joeyfield013',
    maintainer_email='joeyfield013@gmail.com',
    description='ARES PX4 bridge (ENU in/out, offboard heartbeat, landing).',
    license='Apache-2.0',
    entry_points={'console_scripts': ['ares_bridge = ares_bridge.bridge_node:main']},
)
