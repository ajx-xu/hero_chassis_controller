# Hero_chassis_controller
## Dependencies
### ROS
- ROS 1
### Program dependencies
- `catkin`
- `roscpp`
- `roslaunch`
- `controller_interface`
- `hardware_interface`
- `controller_manager`
- `joint_state_controller`
- `control_toolbox`
- `pluginlib`
- `dynamic_reconfigure`
- `geometry_msgs`
- `nav_msgs`
- `tf`
- `socketcan_interface`
- `rm_hw`
- `gazebo_ros`
- `gazebo_ros_control`
- `xacro`
- `rm_description_for_task`
- `teleop_twist_keyboard`
- `rqt_reconfigure`
- `PlotJuggler`
- `RViz`
### Work
- rm_control/rm_hw
- rm_description_for_task
- hero_chassis_controller
#### Run in Gazebo

- source /opt/ros/noetic/setup.bash
- source ~/ros_ws/devel/setup.bash

- roslaunch hero_chassis_controller test.launch

##### This launch starts:

- Gazebo
- The hero robot model
- joint_state_controller
- hero_chassis_controller
- Keyboard teleoperation
#### Run One Real M3508 Motor

##### Link
- sudo ip link set can0 type can bitrate 1000000
- sudo ip link set can0 up
##### Run the controller
- source /opt/ros/noetic/setup.bash
- source ~/ros_ws/devel/setup.bash
- roslaunch hero_chassis_controller motor.launch
###### This launch starts:

- rm_hw
- joint_state_controller
- hero_chassis_controller
- Keyboard teleoperation


##### PID
rosrun rqt_reconfigure rqt_reconfigure