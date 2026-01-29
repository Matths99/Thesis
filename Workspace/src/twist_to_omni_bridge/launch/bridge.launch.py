from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package="twist_to_omni_bridge",
            executable="twist_to_omni_bridge_node",
            name="twist_to_omni_bridge",
            output="screen"
        )
    ])
