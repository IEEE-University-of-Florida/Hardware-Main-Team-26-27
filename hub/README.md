# Hub firmware

The ESP32-S3 runs the OTOS driver and feeds onboard navigation. The SparkFun OTOS combines optical motion and its onboard IMU to report a planar estimate. The race path runs with USB disconnected. The laptop is used for debugging.

```mermaid
flowchart LR
    Sensor[OTOS optical sensor and IMU] -->|I²C| Task[ESP32 sensor task · 50 Hz default]
    Task -->|Latest update| NavQueue[Onboard overwrite queue]
    NavQueue --> Nav[Track progress and motion planner]
    Task -.->|Debug enabled| DebugQueue[Separate overwrite queue]
    DebugQueue --> ROS[Low-priority micro-ROS node]
    ROS -->|Native USB serial| Laptop[Laptop agent · RViz · rosbag2]
```

The sensor task sends valid pose or an invalid update after a read failure. The track-progress task passes localization to motion planning and flags it invalid after a receive timeout. Course-specific lap counting and motion commands are still TODO. The debug task owns USB and agent discovery, publishing, clock synchronization, and reconnects. Each queue holds one sample and the sensor task can overwrite it immediately.

| Module | Responsibility |
| --- | --- |
| `main.cpp` | Set up the I²C bus, queues, and firmware tasks. |
| `board_config.hpp` | Read the configured OTOS GPIO assignments. |
| `camera` | Configure the camera and capture frames. |
| `vision` | Detect the green flag, pit assignment AprilTag, and track or obstacle cues. |
| `otos_localization` | Return a timestamped planar pose (`x`, `y`, heading) and tracking status from the SparkFun OTOS. |
| `otos_esp_idf_bus` | Connect the portable OTOS driver to the ESP-IDF I²C master. |
| `otos_odometry` | Convert OTOS samples to ROS odometry conventions and estimate covariance from observed travel. |
| `otos_task` | Sample at the configured rate and write the latest update to the queues. |
| `ros_debug_task` | Send optional USB telemetry from the `otos_odometry` node. |
| `track_progress` | Use pose and available course observations to track lap crossings and approach to pit and finish areas. |
| `race_state_machine` | Wait for start, handle pit entry and exit, and stop at the finish or match timeout. |
| `motion_planner` | Turn race intent and sensor observations into four drivetrain requests and a separate downforce request. |
| `pico_link` | Send motor requests and receive controller status using the shared protocol. |

## ESP32 firmware build

Use a Linux development environment with ESP-IDF 5.4 activated and GNU Make installed. From `hub/`, install the Jazzy component's build dependencies, then select the target and configure **Hub hardware**. Set the actual SDA and SCL GPIOs and leave `HUB_ROS_DEBUG` off for the race build. Enter measured calibration values using the [OTOS bring-up plan](docs/otos_bringup.md).

```sh
python -m pip install catkin_pkg colcon-common-extensions lark
idf.py set-target esp32s3
idf.py menuconfig
idf.py build
idf.py -p /dev/ttyACM0 flash
```

Use the board's actual flashing port in place of `/dev/ttyACM0`. The sensor task retries startup every two seconds, so keep the robot stationary until it finishes calibration. Reads are paced by FreeRTOS at `HUB_OTOS_RATE_HZ`, with console output every `HUB_OTOS_LOG_INTERVAL` samples. After startup, read failures and sensor warnings are reported without triggering recalibration. [ESP-IDF build guide](https://docs.espressif.com/projects/esp-idf/en/stable/esp32s3/get-started/start-project.html)

## ROS 2 on the ESP32

For laptop debugging, enable `HUB_ROS_DEBUG` under **Hub hardware**, rebuild, and flash. The `otos_odometry` node publishes best-effort `/odom` and `/imu`. Odometry reports pose in `odom` and twist in `base_link`. IMU reports planar acceleration, yaw and yaw rate for `base_link`. Both messages come from the same OTOS estimate. The node synchronizes its clock with the agent and timestamps messages at the sensor sample time.

The ESP32-S3 native USB Serial/JTAG connection carries XRCE-DDS after boot. The custom transport uses a 1024-byte MTU to fit a best-effort odometry message and both covariance arrays in one packet. The primary console defaults to UART0, and the secondary USB console is disabled. Use a separate UART adapter for console logs and calibration output. Close any native USB serial monitor before opening the agent. [Jazzy micro-ROS component](https://github.com/micro-ROS/micro_ros_espidf_component/tree/jazzy) · [ESP32-S3 USB Serial/JTAG](https://docs.espressif.com/projects/esp-idf/en/v5.4.4/esp32s3/api-reference/peripherals/usb_serial_jtag.html)

On the Jazzy laptop, source ROS 2 and the agent workspace if applicable, then run the agent from a terminal. The [laptop debug tools](ros2_host/README.md) also include an RViz launch and bag-recording commands.

```sh
source /opt/ros/jazzy/setup.bash
ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyACM0
```

## Status

| Area | Status |
| --- | --- |
| OTOS C++ driver, frame conversion, and ROS message fields | Covered by the [host tests](otos_driver/README.md) |
| ESP32-S3 firmware with debug enabled and disabled | Both configurations are in the [Hub workflow](../.github/workflows/hub.yml) |
| Live sensor, I²C wiring, and calibration | Hardware validation pending |
| USB agent discovery, reconnect, timestamps, and topic rate | Hardware validation pending |
| Course-specific lap counting and motion commands | TODO |
| 1 m square trials and untethered three-lap drift | [Hardware results pending](docs/otos_bringup.md) |
