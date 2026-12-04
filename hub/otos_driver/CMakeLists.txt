cmake_minimum_required(VERSION 3.20)
project(otos_simulator LANGUAGES CXX)

enable_testing()
add_executable(otos_tests
    src/otos.cpp
    test/test_otos.cpp
    ../src/otos_localization.cpp
    ../src/otos_odometry.cpp
)
target_include_directories(otos_tests PRIVATE src test ../include)
target_compile_features(otos_tests PRIVATE cxx_std_11)
add_test(NAME otos_simulator COMMAND otos_tests)

add_executable(otos_esp_bus_tests test/test_esp_bus.cpp ../src/otos_esp_idf_bus.cpp)
target_include_directories(otos_esp_bus_tests PRIVATE src ../include test/esp_stubs)
target_compile_features(otos_esp_bus_tests PRIVATE cxx_std_11)
add_test(NAME otos_esp_bus COMMAND otos_esp_bus_tests)

add_executable(otos_ros_messages_tests test/test_ros_debug_messages.cpp)
target_include_directories(otos_ros_messages_tests PRIVATE src ../include)
target_compile_features(otos_ros_messages_tests PRIVATE cxx_std_11)
add_test(NAME otos_ros_messages COMMAND otos_ros_messages_tests)
