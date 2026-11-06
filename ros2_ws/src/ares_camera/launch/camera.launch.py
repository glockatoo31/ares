"""Gazebo camera -> ROS 2: ros_gz_bridge (config generated from sim/camera_spec.yaml) + realsense-compatibility shim + static TF.
Usage: ros2 launch ares_camera camera.launch.py [cloud_rate_hz:=10] [cloud_decimation:=2] [publish_cloud:=true]"""
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

SIM = os.path.expanduser('~/ares/sim')


def generate_launch_description():
    args = [DeclareLaunchArgument('cloud_rate_hz', default_value='10.0'),
            DeclareLaunchArgument('cloud_decimation', default_value='2'),
            DeclareLaunchArgument('publish_cloud', default_value='true')]
    bridge = Node(package='ros_gz_bridge', executable='parameter_bridge', name='ares_camera_bridge',
                  parameters=[{'config_file': os.path.join(SIM, 'camera_bridge.yaml')}], output='screen')
    shim = Node(package='ares_camera', executable='camera_shim', name='ares_camera_shim', output='screen',
                parameters=[{'spec_path': os.path.join(SIM, 'camera_spec.yaml'),
                             'cloud_rate_hz': LaunchConfiguration('cloud_rate_hz'),
                             'cloud_decimation': LaunchConfiguration('cloud_decimation'),
                             'publish_cloud': LaunchConfiguration('publish_cloud')}])
    tf = Node(package='ares_camera', executable='camera_tf', name='ares_camera_tf', output='screen',
              parameters=[{'spec_path': os.path.join(SIM, 'camera_spec.yaml')}])
    return LaunchDescription(args + [bridge, shim, tf])
