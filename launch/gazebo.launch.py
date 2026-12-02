import os

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

URDF_PATH = '/tmp/omni_robot.urdf'   # RViz "Description File" reads this


def generate_launch_description():
    pkg = get_package_share_directory('omni_robot')
    ros_gz_sim = get_package_share_directory('ros_gz_sim')

    xacro_file = os.path.join(pkg, 'urdf', 'omni_robot.urdf.xacro')
    worlds_dir = os.path.join(pkg, 'worlds')
    bridge_cfg = os.path.join(pkg, 'config', 'bridge.yaml')
    rviz_cfg = os.path.join(pkg, 'rviz', 'display.rviz')

    urdf = xacro.process_file(xacro_file).toxml()
    with open(URDF_PATH, 'w') as f:
        f.write(urdf)

    use_rviz = LaunchConfiguration('rviz')
    rviz_args = ['-d', rviz_cfg] if os.path.exists(rviz_cfg) else []

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim, 'launch', 'gz_sim.launch.py')),
        launch_arguments={
            'gz_args': ['-r ', worlds_dir + '/', LaunchConfiguration('world'), '.sdf'],
        }.items(),
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': urdf, 'use_sim_time': True}],
    )

    # base_link is at axle height, so z = wheel radius puts the wheels on the ground
    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-topic', 'robot_description', '-name', 'omni_robot',
                   '-x', '0', '-y', '0', '-z', '0.05'],
        output='screen',
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        parameters=[{'config_file': bridge_cfg}],
        output='screen',
    )

    kinematics = Node(
        package='omni_robot',
        executable='kinematics_node',
        name='kinematics_node',
        parameters=[{'use_sim': True, 'use_sim_time': True}],
        output='screen',
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=rviz_args,
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(use_rviz),
    )

    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true',
                              description='Start RViz alongside Gazebo'),
        DeclareLaunchArgument('world', default_value='warehouse',
                              description='World file name in worlds/ (warehouse or omni_world)'),
        gazebo,
        robot_state_publisher,
        spawn,
        bridge,
        kinematics,
        rviz,
    ])
