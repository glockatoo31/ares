"""Virtual sensors (VIO and depth-camera range; no barometer: there is no usable air pressure on Mars) from ground truth.  Needs: sim running, sim bridges (ground truth + /clock), static camera TF.
Usage: ros2 launch ares_virtual_sensors virtual_sensors.launch.py [perfect:=true] [config_file:=/path/to/other.yaml] [camera_tf:=false]
  perfect:=true   zero EVERY error term in the YAML (perfect sensors)
  camera_tf:=true also start ares_camera's static transform node (set false if camera.launch.py is already running)."""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

SIM = os.path.expanduser('~/ares/sim')
DEFAULT_CFG = os.path.expanduser('~/ares/ros2_ws/src/ares_virtual_sensors/config/virtual_sensors.yaml')


def generate_launch_description():
    args = [DeclareLaunchArgument('perfect', default_value='false'),
            DeclareLaunchArgument('config_file', default_value=DEFAULT_CFG),
            DeclareLaunchArgument('camera_tf', default_value='true')]
    vs = Node(package='ares_virtual_sensors', executable='virtual_sensors', name='ares_virtual_sensors', output='screen',
              parameters=[{'use_sim_time': True, 'perfect': LaunchConfiguration('perfect'),
                           'config_file': LaunchConfiguration('config_file')}])
    tf = Node(package='ares_camera', executable='camera_tf', name='ares_camera_tf', output='screen',
              parameters=[{'spec_path': os.path.join(SIM, 'camera_spec.yaml')}], condition=IfCondition(LaunchConfiguration('camera_tf')))
    return LaunchDescription(args + [vs, tf])
