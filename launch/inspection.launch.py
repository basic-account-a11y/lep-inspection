from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(package="lep_inspection", executable="mission_node", output="screen"),
        Node(package="lep_inspection", executable="web_bridge", output="screen"),
    ])
