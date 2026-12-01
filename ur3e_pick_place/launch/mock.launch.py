"""Pick and place against the mock controller: tests the whole ROS pipeline without Gazebo.

    ros2 launch ur3e_pick_place mock.launch.py [config:=/path/task.yaml] [log_dir:=/tmp/run1]
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ACTION = '/joint_trajectory_controller/follow_joint_trajectory'


def generate_launch_description():
    pick_place = Node(package='ur3e_pick_place', executable='pick_place', output='screen',
                      parameters=[{'config': LaunchConfiguration('config'),
                                   'gripper': 'stub',
                                   'controller_action': ACTION,
                                   'log_dir': LaunchConfiguration('log_dir')}])
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value='', description='task YAML (empty = default)'),
        DeclareLaunchArgument('log_dir', default_value='', description='run log directory'),
        Node(package='ur3e_pick_place', executable='mock_controller', output='screen',
             parameters=[{'action': ACTION}]),
        pick_place,
        # stop everything when the task finishes (or fails)
        RegisterEventHandler(OnProcessExit(target_action=pick_place,
                                           on_exit=[EmitEvent(event=Shutdown())])),
    ])
