cmake_minimum_required(VERSION 3.22)
project(rerun_ros_bridge)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(rosidl_typesupport_introspection_cpp REQUIRED)
find_package(rmw REQUIRED)
find_package(rerun_sdk REQUIRED)

add_library(rerun_bridge_component SHARED
  src/image_conversion.cpp
  src/message_to_yaml.cpp
  src/rerun_bridge.cpp
  src/spatial_conversion.cpp
)
target_include_directories(rerun_bridge_component PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(rerun_bridge_component PUBLIC
  rclcpp::rclcpp
  rclcpp_components::component
  ${geometry_msgs_TARGETS}
  ${nav_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  ${std_msgs_TARGETS}
  ${tf2_msgs_TARGETS}
  ${visualization_msgs_TARGETS}
  rosidl_typesupport_introspection_cpp::rosidl_typesupport_introspection_cpp
  rmw::rmw
  rerun_sdk
)
rclcpp_components_register_nodes(rerun_bridge_component "rerun_ros_bridge::RerunBridge")

# The standalone executable spins the callback-group events executor with one
# thread per callback group (src/main.cpp).
add_executable(rerun_bridge src/main.cpp)
target_link_libraries(rerun_bridge PRIVATE rerun_bridge_component)

# ROS message packages export their Python bindings as link dependencies. Those
# libraries reference Python symbols that only resolve inside a Python process: on
# macOS loading them aborts a C++ executable, and recent GNU linkers refuse to link
# one. Drop the libraries nothing here uses.
function(drop_unused_libraries target)
  if(APPLE)
    target_link_options(${target} PRIVATE -Wl,-dead_strip_dylibs)
  else()
    target_link_options(${target} PRIVATE -Wl,--as-needed)
  endif()
endfunction()
foreach(target rerun_bridge_component rerun_bridge)
  drop_unused_libraries(${target})
endforeach()

install(TARGETS rerun_bridge_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(TARGETS rerun_bridge DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_image_conversion test/test_image_conversion.cpp src/image_conversion.cpp)
  target_include_directories(test_image_conversion PRIVATE include)
  target_link_libraries(test_image_conversion rerun_sdk)
  ament_add_gtest(test_urdf_frames test/test_urdf_frames.cpp)
  target_include_directories(test_urdf_frames PRIVATE include)
  ament_add_gtest(test_bind_address test/test_bind_address.cpp)
  target_include_directories(test_bind_address PRIVATE include)
  ament_add_gtest(test_spatial_conversion test/test_spatial_conversion.cpp src/spatial_conversion.cpp)
  target_include_directories(test_spatial_conversion PRIVATE include)
  target_link_libraries(test_spatial_conversion rerun_sdk
    ${geometry_msgs_TARGETS} ${nav_msgs_TARGETS} ${sensor_msgs_TARGETS} ${std_msgs_TARGETS}
    ${visualization_msgs_TARGETS})
  foreach(target test_image_conversion test_urdf_frames test_bind_address test_spatial_conversion)
    drop_unused_libraries(${target})
  endforeach()
endif()

ament_package()
