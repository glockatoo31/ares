from setuptools import find_packages, setup

package_name = 'ares_offboard'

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
    description='ARES mission client (hover, square): publishes ENU setpoints for ares_bridge.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'square_client = ares_offboard.square_client:main',
        ],
    },
)
