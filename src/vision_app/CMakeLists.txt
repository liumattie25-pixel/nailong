cmake_minimum_required(VERSION 3.8)
project(vision_app)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)


find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(vision_interface REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core video calib3d)


add_executable(control_node
  src/control_node.cpp
  src/detect.cpp
  src/tracker.cpp
  src/speed.cpp
  src/serial.cpp
)


target_include_directories(control_node PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${OpenCV_INCLUDE_DIRS}
)


ament_target_dependencies(control_node
  rclcpp
  vision_interface
)


target_link_libraries(control_node
  ${OpenCV_LIBS}
)


install(TARGETS control_node
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)
ament_package()
