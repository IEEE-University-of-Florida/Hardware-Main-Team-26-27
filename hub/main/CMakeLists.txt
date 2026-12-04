idf_component_register(
    SRCS
        "../src/main.cpp"
        "../src/otos_task.cpp"
        "../src/track_progress.cpp"
        "../src/motion_planner.cpp"
        "../src/otos_localization.cpp"
        "../src/otos_odometry.cpp"
        "../src/otos_esp_idf_bus.cpp"
        "../otos_driver/src/otos.cpp"
    INCLUDE_DIRS "../include" "../otos_driver/src"
    PRIV_REQUIRES esp_driver_i2c esp_timer esp_driver_usb_serial_jtag
)

if(CONFIG_HUB_ROS_DEBUG)
    target_sources(${COMPONENT_LIB} PRIVATE "../src/ros_debug_task.cpp")
endif()
