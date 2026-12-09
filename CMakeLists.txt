cmake_minimum_required(VERSION 3.8)
project(exo_sim)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)

add_executable(hello_node src/hello_node.cpp src/pid_controller.cpp src/knee_plant.cpp)
target_include_directories(hello_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_compile_features(hello_node PUBLIC c_std_99 cxx_std_17)

install(TARGETS hello_node DESTINATION lib/${PROJECT_NAME})

add_executable(test_pid test/test_pid.cpp src/pid_controller.cpp)
target_include_directories(test_pid PRIVATE include)

# Program 3: the knee plant test.
add_executable(test_knee_plant test/test_knee_plant.cpp src/knee_plant.cpp)
target_include_directories(test_knee_plant PRIVATE include)

# Program 4: knee_sim_node, a real ROS 2 node that publishes topics.
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
add_executable(knee_sim_node src/knee_sim_node.cpp src/pid_controller.cpp src/knee_plant.cpp)
target_include_directories(knee_sim_node PRIVATE include)
ament_target_dependencies(knee_sim_node rclcpp std_msgs)
install(TARGETS knee_sim_node DESTINATION lib/${PROJECT_NAME})

# Programs 5 and 6: the knee and the controller as separate nodes.
add_executable(knee_node src/knee_node.cpp src/knee_plant.cpp)
target_include_directories(knee_node PRIVATE include)
ament_target_dependencies(knee_node rclcpp std_msgs sensor_msgs)
add_executable(controller_node src/controller_node.cpp src/pid_controller.cpp src/gait_trajectory.cpp src/knee_plant.cpp src/safety_limits.cpp)
target_include_directories(controller_node PRIVATE include)
ament_target_dependencies(controller_node rclcpp std_msgs sensor_msgs)
add_executable(runner_node src/runner_node.cpp src/gait_trajectory.cpp src/knee_plant.cpp)
target_include_directories(runner_node PRIVATE include)
ament_target_dependencies(runner_node rclcpp std_msgs sensor_msgs)
install(TARGETS knee_node controller_node runner_node DESTINATION lib/${PROJECT_NAME})

# Copy the launch folder to where "ros2 launch" looks.
install(DIRECTORY launch config data worlds DESTINATION share/${PROJECT_NAME})

# Program 7: the gait trajectory test.
add_executable(test_gait_trajectory test/test_gait_trajectory.cpp src/gait_trajectory.cpp)
target_include_directories(test_gait_trajectory PRIVATE include)

# Program 8: the safety layer test.
add_executable(test_safety_limits test/test_safety_limits.cpp src/safety_limits.cpp)
target_include_directories(test_safety_limits PRIVATE include)

# Program 9: adapter between the Gazebo leg and the rest of the system.
add_executable(gz_knee_node src/gz_knee_node.cpp)
ament_target_dependencies(gz_knee_node rclcpp std_msgs sensor_msgs)
install(TARGETS gz_knee_node DESTINATION lib/${PROJECT_NAME})

ament_package()
