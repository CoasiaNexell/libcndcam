# SPDX-License-Identifier: Apache-2.0
# Copyright (c) 2026 CoAsia Nexell Co., Ltd.
cmake_minimum_required(VERSION 3.8)
project(cndcam_ros)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(message_filters REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(cndcam_depthcam REQUIRED CONFIG)
find_package(cndcam_calibstore REQUIRED CONFIG)
find_package(cndcam_rectify REQUIRED CONFIG)
find_package(cndcam_calcdepth REQUIRED CONFIG)
# depth/image_color (common_utils.cpp): the OpenCV libcndcam itself links,
# /usr/local 4.10 -- not the system 4.8 Jetson also carries, so one process
# never loads two OpenCVs. EXACT makes a wrong pick fail here.
find_package(OpenCV 4.10 EXACT REQUIRED COMPONENTS core imgproc)

include_directories(include)

# USB 1-Node: a Composable Node (loadable by a component container) plus a
# standalone executable with its own main(), so --help/parameter validation
# can run without a container (see usb_camera_node_main.cpp).
add_library(usb_camera_node_component SHARED
  src/usb_camera_node.cpp
  src/camera_info.cpp
  src/common_utils.cpp
  src/msg_utils.cpp)
ament_target_dependencies(usb_camera_node_component
  rclcpp rclcpp_components sensor_msgs)
target_link_libraries(usb_camera_node_component cndcam::depthcam cndcam::calibstore opencv_core opencv_imgproc)
target_include_directories(usb_camera_node_component PRIVATE ${OpenCV_INCLUDE_DIRS})
# Humble's rclcpp_components_register_node() requires an EXECUTABLE argument
# (it always generates one); that generated binary has no --help handling, so
# it is a secondary entry point. usb_camera_node (below) is the one meant for
# normal use. The PLUGIN registration itself -- what makes the component
# loadable by a container with `ros2 component load` -- happens regardless.
rclcpp_components_register_node(usb_camera_node_component
  PLUGIN "cndcam_ros::UsbCameraNode"
  EXECUTABLE usb_camera_node_component_main
)

add_executable(usb_camera_node src/usb_camera_node_main.cpp)
ament_target_dependencies(usb_camera_node rclcpp)
target_link_libraries(usb_camera_node usb_camera_node_component)

# GMSL 2-Node, node 1 of 2 (capture+ISP). Same component+standalone-exe shape
# as the USB node above.
add_library(gmsl_capture_isp_node_component SHARED
  src/gmsl_capture_isp_node.cpp
  src/camera_info.cpp
  src/msg_utils.cpp)
ament_target_dependencies(gmsl_capture_isp_node_component
  rclcpp rclcpp_components sensor_msgs)
target_link_libraries(gmsl_capture_isp_node_component cndcam::depthcam cndcam::calibstore)
rclcpp_components_register_node(gmsl_capture_isp_node_component
  PLUGIN "cndcam_ros::GmslCaptureIspNode"
  EXECUTABLE gmsl_capture_isp_node_component_main
)

add_executable(gmsl_capture_isp_node src/gmsl_capture_isp_node_main.cpp)
ament_target_dependencies(gmsl_capture_isp_node rclcpp)
target_link_libraries(gmsl_capture_isp_node gmsl_capture_isp_node_component)

# GMSL 2-Node, node 2 of 2 (rectify+depth). Opens no camera and reads no
# module memory -- images and calibration both come from Node 1's topics --
# so it needs cndcam_rectify/cndcam_calcdepth only (not cndcam_depthcam or
# cndcam_calibstore) plus message_filters to pair the left/right messages by
# their shared header.stamp.
add_library(stereo_depth_node_component SHARED
  src/stereo_depth_node.cpp
  src/camera_info.cpp
  src/common_utils.cpp
  src/msg_utils.cpp)
ament_target_dependencies(stereo_depth_node_component
  rclcpp rclcpp_components sensor_msgs message_filters ament_index_cpp)
target_link_libraries(stereo_depth_node_component cndcam::rectify cndcam::calcdepth
  opencv_core opencv_imgproc)
target_include_directories(stereo_depth_node_component PRIVATE ${OpenCV_INCLUDE_DIRS})
rclcpp_components_register_node(stereo_depth_node_component
  PLUGIN "cndcam_ros::StereoDepthNode"
  EXECUTABLE stereo_depth_node_component_main
)

add_executable(stereo_depth_node src/stereo_depth_node_main.cpp)
ament_target_dependencies(stereo_depth_node rclcpp)
target_link_libraries(stereo_depth_node stereo_depth_node_component)

# The installed SDK has private transitive deps (e.g. depthcam -> depthfilter).
# DT_RUNPATH only covers direct deps, so use DT_RPATH to find them without
# touching the SDK install (same approach as libcndcam's own tutorial_depth).
if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
  foreach(target usb_camera_node_component usb_camera_node
                 gmsl_capture_isp_node_component gmsl_capture_isp_node
                 stereo_depth_node_component stereo_depth_node)
    set_target_properties(${target} PROPERTIES
      BUILD_RPATH "$<TARGET_FILE_DIR:cndcam::depthcam>")
    target_link_options(${target} PRIVATE "LINKER:--disable-new-dtags")
  endforeach()
endif()

install(TARGETS usb_camera_node_component gmsl_capture_isp_node_component stereo_depth_node_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

install(TARGETS usb_camera_node gmsl_capture_isp_node stereo_depth_node
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY include/
  DESTINATION include)

install(DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch)

install(DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config)

# The calibration checks (camera_info.cpp) on synthetic CameraInfo: no camera,
# no SDK library beyond the headers. Skipped where ament_cmake_gtest is missing.
if(BUILD_TESTING)
  find_package(ament_cmake_gtest QUIET)
  if(ament_cmake_gtest_FOUND)
    ament_add_gtest(test_camera_info test/test_camera_info.cpp src/camera_info.cpp)
    ament_target_dependencies(test_camera_info sensor_msgs)
    target_link_libraries(test_camera_info cndcam::depthcam)
  endif()
endif()

ament_package()
