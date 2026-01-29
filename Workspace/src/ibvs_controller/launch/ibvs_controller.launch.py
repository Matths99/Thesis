from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='ibvs_controller',
            executable='ibvs_controller_node',
            name='ibvs_controller',
            output='screen',
            parameters=[
                {'lambda_gain': 0.8},
                {'Z0': 2.0},
                {'limit_vxy': 0.5},
                {'limit_wz': 1.0},
                {'publish_rate_hz': 60.0},
                {'planar_mode': True}
            ]
        )
    ])
