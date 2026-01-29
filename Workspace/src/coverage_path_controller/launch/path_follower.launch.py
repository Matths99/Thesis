from launch import LaunchDescription
from launch_ros.actions import Node
def generate_launch_description():
    return LaunchDescription([
        Node(
            package='coverage_path_controller',
            executable='path_follower',
            name='path_follower',
            output='screen',
            parameters=[{
                'path_topic': '/mission_path',
                'odom_topic': '/odom',
                'cmd_vel_topic': '/cmd_vel',
                'control_rate_hz': 20.0,
                'lookahead_distance': 0.5,
                'goal_tolerance_xy': 0.1,
                'goal_tolerance_yaw': 0.15,
                'kp_position': 1.0,
                'kp_orientation': 1.5,
                'max_linear_speed': 0.5,
                'max_strafe_speed': 0.5,
                'max_angular_speed': 1.0,
                'holonomic': True,
            }]
        )
    ])
