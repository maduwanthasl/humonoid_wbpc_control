import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch.actions import ExecuteProcess

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution

from launch_ros.actions import Node


def generate_launch_description():
    # Configure ROS nodes for launch

  
    # Setup project paths
    pkg_project_bringup = get_package_share_directory('ros_gz_h1_bringup')
    pkg_project_gazebo = get_package_share_directory('ros_gz_h1_gazebo')
    pkg_project_description = get_package_share_directory('ros_gz_h1_description')

    # Load the URDF instead of SDF, since the robot state publisher works better with URDF
    urdf_file = os.path.join(pkg_project_description, 'models/h1_ign', 'h1_2_handless.urdf')
    with open(urdf_file, 'r') as infp:
        urdf_description = infp.read()

    # Setup to launch the simulator and Gazebo world
    # Launch Gazebo server (headless) without LD_PRELOAD
    world_path = os.path.join(pkg_project_gazebo, 'worlds', 'empty_h1.sdf')
    gz_server = ExecuteProcess(
        cmd=['gz', 'sim', '-r', '-s', world_path],
        output='screen',
        shell=False
    )
    
    # Launch Gazebo GUI with LD_PRELOAD to fix snap library conflicts
    gz_gui = ExecuteProcess(
        cmd=['gz', 'sim', '-g'],
        output='screen',
        shell=False,
        additional_env={'LD_PRELOAD': '/lib/x86_64-linux-gnu/libpthread.so.0:/lib/x86_64-linux-gnu/libc.so.6'}
    )

    # Takes the description and joint angles as inputs and publishes the 3D poses of the robot links
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='both',
        parameters=[
            {'use_sim_time': True},
            {'robot_description': urdf_description}
        ]
    )    

    # Bridge ROS topics and Gazebo messages for establishing communication
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        parameters=[{
            'config_file': os.path.join(pkg_project_bringup, 'config', 'ros_gz_h1_bridge.yaml'),
            'qos_overrides./tf_static.publisher.durability': 'transient_local',
        }],
        output='screen'
    )

    # Visualize in RViz
    rviz = Node(
       package='rviz2',
       executable='rviz2',
       arguments=['-d', os.path.join(pkg_project_bringup, 'config', 'check_joints_gz.rviz'),
                  '--ros-args', '--log-level', 'error'],  # Suppress TF warnings
       condition=IfCondition(LaunchConfiguration('rviz')),
       additional_env={'LD_PRELOAD': '/lib/x86_64-linux-gnu/libpthread.so.0:/lib/x86_64-linux-gnu/libc.so.6'}
    )

    # Publish static TF from odom to pelvis (robot root) so RViz fixed frame 'odom' exists
    # The Gazebo odometry plugin publishes odom->pelvis, but we need a static identity 
    # transform at startup or use a different approach. Better: publish odom as world frame.
    static_tf_odom = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='odom_to_world',
        arguments=['0', '0', '0', '0', '0', '0', 'odom', 'world'],
        parameters=[{'use_sim_time': True}]
    )

    return LaunchDescription([
        gz_server,
        gz_gui,
        DeclareLaunchArgument('rviz', default_value='true',
                              description='Open RViz.'), 
        bridge,
        robot_state_publisher,
        static_tf_odom,
        rviz
    ])
