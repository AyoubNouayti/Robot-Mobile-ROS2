cmake_minimum_required(VERSION 3.8)
project(camera_tracking)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -O2)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED)

add_executable(camera_tracking src/camera_tracking.cpp)
ament_target_dependencies(camera_tracking rclcpp std_msgs sensor_msgs cv_bridge)
target_link_libraries(camera_tracking ${OpenCV_LIBS})

install(TARGETS camera_tracking DESTINATION lib/${PROJECT_NAME})

ament_package()
