# smooth_teleop_twist
## What is it for
this package is to lower level of ros2 official teleop_twist_keyboard due to lack of acceleration and deacceleration machanism
## How to use
1. Place this package in ${your_workspace}/src
2. cd to your workspace folder, then use colcon build
3. startup: ros2 launch smooth_teleop_twist launch_smooth_teleop_keyboard.launch.py
4. startup twist publisher: ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r /cmd_vel:=/cmd_vel_unsmooth
## Subscribtion and publication
### Subscribtion
cmd_vel_unsmooth(geometry_msgs/msg/Twist): normal cmd vel message, if you use official package, you should remap the cmd_vel to cmd_vel_unsmooth
### Publication
cmd_vel(geometry_msgs/msg/Twist): smoothed cmd_vel topic, with accel and deaccel control

## Parameters
**max_acceleration_linear**: speed up accel
**max_deceleration_linear**: speed down accel
**max_acceleration_angular**: angular accel, same as deaccel is suggested
**max_deceleration_angular**: angular deaccel, same as accel is suggested
**control_rate**: publication frequency
**timeout**: control input timeout, if subscription not comming longer than timeout, it will slow down to stop with deaccel.

## Running machanism
**No subscrption within timeout**: no message output via topic.  
**Current speed is positive and command is negative**: it will slow down to 0 with deaccel then speed up to command with accel, and vise versa.
**Timeout**: it runs a timer for timeout checking, when dt(now - last_input_time) > timeout(parameter), it output a slow down to stop, and finally publish all-zero twist message for 5 times, then it stop publishing.
