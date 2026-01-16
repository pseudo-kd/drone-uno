from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():

    return LaunchDescription([

        # -------------------------
        # Mission Manager (uses ArduPilot native takeoff command)
        # -------------------------
        Node(
            package='drone_uno',
            executable='mission_manager',
            name='mission_manager',
            output='screen'
        ),

    ])