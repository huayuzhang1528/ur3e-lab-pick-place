"""Pick and place in Gazebo with the UR3e from ur_simulation_gz and the stub gripper.

Needs:  sudo apt install ros-jazzy-ur-simulation-gz
Run:    ros2 launch ur3e_pick_place sim.launch.py [launch_rviz:=true] [start_task:=false]

No gripper is mounted: the arm plans for the Hand-E TCP (156.5 mm below the flange), so the
flange stops that far above the cube, and the stub gripper only logs open/close. With
start_task:=false only the simulation starts; then run
    ros2 run ur3e_pick_place pick_place --ros-args -p use_sim_time:=true
For the (placeholder) Hand-E version see sim_hande.launch.py.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    world = PathJoinSubstitution([FindPackageShare('ur3e_pick_place'), 'worlds', 'pick_place.sdf'])
    ur_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare('ur_simulation_gz'), 'launch', 'ur_sim_control.launch.py'])),
        launch_arguments={'ur_type': 'ur3e',
                          'world_file': world,
                          'launch_rviz': LaunchConfiguration('launch_rviz'),
                          'gazebo_gui': LaunchConfiguration('gazebo_gui'),
                          'initial_joint_controller': 'joint_trajectory_controller'}.items())
    task = Node(package='ur3e_pick_place', executable='pick_place', output='screen',
                condition=IfCondition(LaunchConfiguration('start_task')),
                parameters=[{'use_sim_time': True,
                             'config': LaunchConfiguration('config'),
                             'gripper': 'stub',
                             'controller_action':
                                 '/joint_trajectory_controller/follow_joint_trajectory',
                             'log_dir': LaunchConfiguration('log_dir')}])
    return LaunchDescription([
        DeclareLaunchArgument('launch_rviz', default_value='false'),
        DeclareLaunchArgument('gazebo_gui', default_value='true'),
        DeclareLaunchArgument('start_task', default_value='true'),
        DeclareLaunchArgument('config', default_value='', description='task YAML'),
        DeclareLaunchArgument('log_dir', default_value='', description='run log directory'),
        ur_sim,
        task,
    ])
