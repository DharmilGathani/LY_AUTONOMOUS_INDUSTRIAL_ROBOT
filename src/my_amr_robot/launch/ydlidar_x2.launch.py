import os
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():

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
            'range_min':            0.1,
            'range_max':            10.0,
            'frequency':            6.0,
            'invalid_range_is_inf': False
        }]
    )

    return LaunchDescription([ydlidar_node])
