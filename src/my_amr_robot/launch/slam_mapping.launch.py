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
    slam_config = os.path.join(pkg_path, 'config', 'slam_config.yaml')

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

    # Static TF — base_link to laser_frame
    static_tf_node = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_tf_base_to_laser',
        arguments=['0', '0', '0.115', '0', '0', '0', '1',
                   'base_link', 'laser_frame'],
    )

    # YDLidar Node
    ydlidar_node = Node(
        package='ydlidar_ros2_driver',
        executable='ydlidar_ros2_driver_node',
        name='ydlidar_ros2_driver_node',
        output='screen',
        parameters=[{
            'port':                 '/dev/ttyUSB0',
            'frame_id':             'laser_frame',
            'baudrate':             115200,
            'lidar_type':           1,
            'device_type':          0,
            'sample_rate':          3,
            'abnormal_check_count': 4,
            'fixed_resolution':     False,
            'reversion':            False,
            'inverted':             False,
            'auto_reconnect':       True,
            'isSingleChannel':      True,
            'intensity':            False,
            'support_motor_dtr':    True,
            'angle_min':           -180.0,
            'angle_max':            180.0,
            'range_min':            0.12,
            'range_max':            8.0,
            'frequency':            6.0,
            'invalid_range_is_inf': False
        }]
    )

    # rf2o Lidar Odometry
    rf2o_node = Node(
        package='rf2o_laser_odometry',
        executable='rf2o_laser_odometry_node',
        name='rf2o_laser_odometry_node',
        output='screen',
        parameters=[{
            'laser_scan_topic':     '/scan',
            'odom_topic':           '/odom',
            'publish_tf':           True,
            'base_frame_id':        'base_link',
            'odom_frame_id':        'odom',
            'init_pose_from_topic': '',
            'freq':                 10.0,
        }]
    )

    # SLAM Toolbox
    slam_node = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[slam_config, {'use_sim_time': False}]
    )

    return LaunchDescription([
        robot_state_publisher,
        static_tf_node,
        ydlidar_node,
        TimerAction(period=2.0, actions=[rf2o_node]),
        TimerAction(period=4.0, actions=[slam_node]),
    ])
