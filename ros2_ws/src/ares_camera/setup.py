from setuptools import find_packages, setup
package_name = 'ares_camera'
setup(
    name=package_name, version='0.1.0', packages=find_packages(),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/camera.launch.py']),
    ],
    install_requires=['setuptools'], zip_safe=True,
    maintainer='joeyfield013', maintainer_email='joeyfield013@gmail.com',
    description='ARES simulated D435i camera shim and launch.', license='Apache-2.0',
    entry_points={'console_scripts': ['camera_shim = ares_camera.camera_shim:main', 'camera_tf = ares_camera.camera_tf:main']},
)
