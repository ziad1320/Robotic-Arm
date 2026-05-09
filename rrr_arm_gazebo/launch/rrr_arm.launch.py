import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

def generate_launch_description():
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')
    pkg_rrr_arm = get_package_share_directory('rrr_arm_gazebo')
    urdf_file = os.path.join(pkg_rrr_arm, 'urdf', 'rrr_arm.urdf')
    
    with open(urdf_file, 'r') as infp:
        robot_desc = infp.read().replace('$(find rrr_arm_gazebo)', pkg_rrr_arm)

    return LaunchDescription([
        # Launch Gazebo Harmonic
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')
            ),
            launch_arguments={'gz_args': '-r empty.sdf'}.items(),
        ),
        
        # Publish Robot State
        Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen', parameters=[{'robot_description': robot_desc, 'use_sim_time': True}]),
        
        # Spawn the Robot in Gazebo Harmonic
        Node(package='ros_gz_sim', executable='create', arguments=['-name', 'rrr_arm', '-topic', 'robot_description'], output='screen'),
        
        # CRITICAL FIX: The Clock Bridge
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
            output='screen'
        ),
        
        # Load Controllers
        ExecuteProcess(cmd=['ros2', 'control', 'load_controller', '--set-state', 'active', 'joint_state_broadcaster'], output='screen'),
        ExecuteProcess(cmd=['ros2', 'control', 'load_controller', '--set-state', 'active', 'joint_position_controller'], output='screen')
    ])