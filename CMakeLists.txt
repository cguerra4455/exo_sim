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

ament_package()
