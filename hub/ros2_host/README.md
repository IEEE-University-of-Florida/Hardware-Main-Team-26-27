# Laptop debug tools

Use a Linux laptop with ROS 2 Jazzy, RViz 2, rosbag2, and the Jazzy micro-ROS Agent. Source your Jazzy environment and the agent workspace if the agent was built separately. [Agent source and installation](https://github.com/micro-ROS/micro-ROS-Agent/tree/jazzy)

Flash firmware built with `HUB_ROS_DEBUG` enabled and connect the ESP32-S3 native USB Serial/JTAG port. Find the port with `ls /dev/serial/by-id/` and close any serial monitor using it. The examples below use `/dev/ttyACM0`. Use a separate UART0 adapter for console output.

From `hub/`, launch the serial agent and RViz together.

```sh
source /opt/ros/jazzy/setup.bash
ros2 launch "$(pwd)/ros2_host/otos_debug.launch.py" port:=/dev/ttyACM0
```

For a terminal-only session, run the agent by itself.

```sh
ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyACM0
```

In another sourced terminal, inspect the topics or record a run.

```sh
ros2 topic echo /odom --qos-reliability best_effort --once
ros2 topic echo /imu --qos-reliability best_effort --once
ros2 topic hz /odom
ros2 bag record -o otos_bench /odom /imu
```

RViz uses `odom` as its fixed frame and subscribes directly to `/odom`. The message reports the robot as `base_link`. This setup displays the odometry without a TF broadcaster. Start with the board stationary so its IMU can calibrate.
