"""PLACEHOLDER until Part B: pick and place in Gazebo with a Robotiq Hand-E on the UR3e.

Part B owns the gripper model and its controller. This file and urdf/ur3e_hande_gz.urdf.xacro
are a stand-in so Part C's HandEGripper can be exercised; replace them with Part B's setup.
Known issue: grasping the cube is not reliable yet (fingers sometimes do not close).

Needs:  sudo apt install ros-jazzy-ur-simulation-gz
        robotiq_hande_description in the workspace (github.com/macmacal/robotiq_hande_description)
Run:    ros2 launch ur3e_pick_place sim_hande.launch.py [launch_rviz:=true] [start_task:=false]
                                                  [gripper:=stub] [gazebo_gui:=false]

With start_task:=false only the simulation starts; then run
    ros2 run ur3e_pick_place pick_place --ros-args -p use_sim_time:=true -p gripper:=hande

This follows ur_simulation_gz/launch/ur_sim_control.launch.py, but passes the robot
description as a plain string (the Hand-E xacro has comments that break the YAML parsing
of the UR launch file) and also starts the Hand-E gripper_controller.
"""

import os

from ament_index_python.packages import get_package_prefix
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument,
                            IncludeLaunchDescription, RegisterEventHandler)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (Command, FindExecutable, IfElseSubstitution,
                                  LaunchConfiguration, PathJoinSubstitution)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = FindPackageShare('ur3e_pick_place')
    world = PathJoinSubstitution([share, 'worlds', 'pick_place.sdf'])
    controllers = PathJoinSubstitution([share, 'config', 'ur3e_hande_controllers.yaml'])
    # Gazebo resolves package://robotiq_hande_description/... meshes through this path
    hande_share = os.path.join(get_package_prefix('robotiq_hande_description'), 'share')

    description = ParameterValue(Command([
        FindExecutable(name='xacro'), ' ',
        PathJoinSubstitution([share, 'urdf', 'ur3e_hande_gz.urdf.xacro']),
        ' name:=ur ur_type:=ur3e tf_prefix:="" simulation_controllers:=', controllers]),
        value_type=str)

    def spawner(name):
        return Node(package='controller_manager', executable='spawner', output='screen',
                    arguments=[name, '-c', '/controller_manager'])

    jsb = spawner('joint_state_broadcaster')
    rviz = Node(package='rviz2', executable='rviz2', output='log',
                arguments=['-d', PathJoinSubstitution(
                    [FindPackageShare('ur_description'), 'rviz', 'view_robot.rviz'])],
                parameters=[{'use_sim_time': True}],
                condition=IfCondition(LaunchConfiguration('launch_rviz')))
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare('ros_gz_sim'), 'launch', 'gz_sim.launch.py'])),
        launch_arguments={'gz_args': IfElseSubstitution(
            LaunchConfiguration('gazebo_gui'),
            if_value=[' -r -v 2 ', world], else_value=[' -s -r -v 2 ', world])}.items())
    task = Node(package='ur3e_pick_place', executable='pick_place', output='screen',
                condition=IfCondition(LaunchConfiguration('start_task')),
                parameters=[{'use_sim_time': True,
                             'config': LaunchConfiguration('config'),
                             'gripper': LaunchConfiguration('gripper'),
                             'controller_action':
                                 '/joint_trajectory_controller/follow_joint_trajectory',
                             'log_dir': LaunchConfiguration('log_dir')}])

    return LaunchDescription([
        DeclareLaunchArgument('launch_rviz', default_value='false'),
        DeclareLaunchArgument('gazebo_gui', default_value='true'),
        DeclareLaunchArgument('start_task', default_value='true'),
        DeclareLaunchArgument('gripper', default_value='hande', description='hande | stub'),
        DeclareLaunchArgument('config', default_value='', description='task YAML'),
        DeclareLaunchArgument('log_dir', default_value='', description='run log directory'),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', hande_share),
        Node(package='robot_state_publisher', executable='robot_state_publisher', output='both',
             parameters=[{'use_sim_time': True, 'robot_description': description}]),
        gazebo,
        Node(package='ros_gz_sim', executable='create', output='screen',
             arguments=['-topic', 'robot_description', '-name', 'ur', '-allow_renaming', 'true']),
        Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
             arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock']),
        jsb,
        spawner('joint_trajectory_controller'),
        spawner('gripper_controller'),
        RegisterEventHandler(OnProcessExit(target_action=jsb, on_exit=[rviz])),
        task,
    ])
