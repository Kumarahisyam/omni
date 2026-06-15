import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    omni_core_dir = get_package_share_directory('omni_core')
    ekf_config_path = os.path.join(omni_core_dir, 'config', 'ekf.yaml')

    serial_bridge_node = Node(
        package='omni_core',
        executable='serial_bridge.py',
        name='serial_bridge_node',
        output='screen',
        parameters=[
            {'port': '/dev/ttyUSB0'},  # Diubah ke USB0
            {'baudrate': 115200}
        ]
    )

    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[ekf_config_path]
    )

    static_tf_imu = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_tf_imu',
        arguments=['0', '0', '0', '0', '0', '0', 'base_link', 'imu_link']
    )

    return LaunchDescription([
        serial_bridge_node,
        ekf_node,
        static_tf_imu
    ])
