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

    # Robot State Publisher
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description_content,
            'use_sim_time': False
        }]
    )

    # Motor Driver Node
    motor_driver = Node(
        package='my_amr_robot',
        executable='motor_driver.py',
        name='motor_driver',
        output='screen'
    )

    # USB Camera Node
    camera_node = Node(
        package='v4l2_camera',
        executable='v4l2_camera_node',
        name='camera',
        output='screen',
        parameters=[{
            'video_device': '/dev/video0',
            'image_size': [640, 480],
            'camera_frame_id': 'camera_link'
        }]
    )

    # RViz2
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen'
    )

    return LaunchDescription([
        robot_state_publisher,
        TimerAction(period=1.0, actions=[motor_driver]),
        TimerAction(period=2.0, actions=[camera_node]),
        TimerAction(period=3.0, actions=[rviz_node]),
    ])
