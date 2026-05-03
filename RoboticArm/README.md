Setup ROS2 environment in Terminal
Colcon build
Install setup.bash

Terminal 1: ros2 run mycobot_arm arm_node
 
 
Terminal 2: ros2 topic pub --once /brick_pose geometry_msgs/msg/Point "{x: 150.0, y: 0.0, z: 50.0}"
 
wait until complete...
 
Terminal 2: ros2 topic pub --once /bin_pose geometry_msgs/msg/Point "{x: 150.0, y: 150.0, z: 50.0}"
 
 
ros2 launch mycobot_arm arm.launch.py
