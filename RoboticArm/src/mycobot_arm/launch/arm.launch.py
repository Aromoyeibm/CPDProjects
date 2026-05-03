from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            output='screen',        # Print all logs to terminal
            emulate_tty=True,       # Ensures coloured log output renders properly
            package='mycobot_arm',
            executable='arm_node',
            name='mycobot_arm_node',            
            parameters=[{
                'port':            '/dev/ttyAMA0',
                'baud':            1000000,
                'speed':           40,
                'approach_offset': 80.0,
                'gripper_open':    100,
                'gripper_close':   30,
                'gripper_delay':   1.5,
                'rx':              180.0,
                'ry':              0.0,
                'rz':              0.0,
                'home_angles':     [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            }],
        )
    ])
