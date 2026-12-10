from glob import glob

from setuptools import find_packages, setup

package_name = 'ares_vio'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['tests']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='joeyfield013',
    maintainer_email='joeyfield013@gmail.com',
    description='ARES VIO (OpenVINS) adapter and launch.',
    license='Apache-2.0',
    entry_points={'console_scripts': ['ov_adapter = ares_vio.ov_adapter:main']},
)
