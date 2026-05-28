import os
import xacro
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import TimerAction
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():

    pkg_path = get_package_share_directory('my_amr_robot')
    xacro_file = os.path.join(pkg_path, 'urdf', 'amr_robot.urdf.xacro')
    robot_description_content = xacro.process_file(xacro_file).toxml()

    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description_content,
            'use_sim_time': False
        }]
    )

    joint_state_publisher_gui_node = Node(
        package='joint_state_publisher_gui',
        executable='joint_state_publisher_gui',
        name='joint_state_publisher_gui',
        output='screen'
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['--fixed-frame', 'base_link']
    )

    return LaunchDescription([
        # Start robot_state_publisher first
        robot_state_publisher_node,

        # Wait 2 seconds then start joint_state_publisher
        TimerAction(
            period=2.0,
            actions=[joint_state_publisher_gui_node]
        ),

        # Wait 3 seconds then start RViz2
        TimerAction(
            period=3.0,
            actions=[rviz_node]
        ),
    ])
