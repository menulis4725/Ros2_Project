from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():

    telemetry_node = Node(
        package='acc_interface',
        executable='tcp_telemetry_rx',
        name='tcp_telemetry_rx',
        parameters=[
            {'bind_ip': '0.0.0.0'},
            {'tcp_port': 9000}
        ],
        output='screen'
    )

    cmd_node = Node(
        package='acc_interface',
        executable='tcp_cmd_tx',
        name='tcp_cmd_tx',
        parameters=[
            {'pi_ip': '172.20.10.2'},   # <-- ใส่ IP Pi ให้ถูก
            {'pi_port': 9001}
        ],
        output='screen'
    )

    gui_node = Node(
        package='acc_interface',
        executable='acc_gui',
        name='acc_gui',
        output='screen'
    )

    return LaunchDescription([
        telemetry_node,
        cmd_node,
        gui_node
    ])
