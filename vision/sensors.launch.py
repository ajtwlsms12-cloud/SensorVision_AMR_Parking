"""Bridge the AMR sensors to ROS 2, publish sensor TF frames, locate the car ahead, propose how to
drive under it, judge the lift and open RViz.

    ros2 launch vision/sensors.launch.py [rviz:=false]

Needs the simulation running with sensors (bash start.sh drive sensors).
"""
from math import pi
from pathlib import Path
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from sensors import CAMERA, CAMERA_OPTICAL_FRAME, LIDARS  # noqa: E402

SIM_TIME = {'use_sim_time': True}


def static_tf(parent, child, x=0., y=0., z=0., roll=0., pitch=0., yaw=0.):
    values = dict(x=x, y=y, z=z, roll=roll, pitch=pitch, yaw=yaw)
    args = [text for key, value in values.items() for text in ('--' + key, str(value))]
    return Node(package='tf2_ros', executable='static_transform_publisher', name=child + '_tf',
                arguments=args + ['--frame-id', parent, '--child-frame-id', child],
                parameters=[SIM_TIME])


def generate_launch_description():
    frames = [static_tf('base_link', m.frame, m.x, m.y, m.z, pitch=m.pitch, yaw=m.yaw)
              for m in (*LIDARS, CAMERA)]
    frames.append(static_tf(CAMERA.frame, CAMERA_OPTICAL_FRAME, roll=-pi / 2, yaw=-pi / 2))
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true'),
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='sensor_bridge',
             parameters=[{'config_file': str(HERE / 'bridge.yaml')}, SIM_TIME]),
        *frames,
        *[ExecuteProcess(name=name, output='screen',
                         cmd=[sys.executable, str(HERE / (name + '.py')), '--ros-args', '-p', 'use_sim_time:=true'])
          for name in ('tire_detector', 'align_controller', 'lift_monitor')],
        Node(package='rviz2', executable='rviz2', name='rviz2',
             arguments=['-d', str(HERE / 'sensors.rviz')], parameters=[SIM_TIME],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
