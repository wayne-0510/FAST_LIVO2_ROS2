cmake_minimum_required(VERSION 3.16)
project(fast_livo_ros2 LANGUAGES C CXX) # C: see fast_livo_core (PCL -> VTK -> MPI_C)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(fast_livo_core REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(image_transport REQUIRED)
find_package(livox_ros_driver2 REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rosbag2_cpp REQUIRED)
find_package(rosbag2_storage REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(yaml-cpp REQUIRED)

add_library(fast_livo_ros2_common STATIC
  src/msg_conversions.cpp
  src/config_loader.cpp
)
set_target_properties(fast_livo_ros2_common PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(fast_livo_ros2_common PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(fast_livo_ros2_common
  builtin_interfaces
  cv_bridge
  geometry_msgs
  livox_ros_driver2
  pcl_conversions
  rcl_interfaces
  rclcpp
  sensor_msgs
  visualization_msgs
)
target_link_libraries(fast_livo_ros2_common
  fast_livo_core::fast_livo_core
  yaml-cpp
)

add_library(fast_livo_component SHARED src/livo_node.cpp)
ament_target_dependencies(fast_livo_component
  cv_bridge
  geometry_msgs
  image_transport
  livox_ros_driver2
  nav_msgs
  pcl_conversions
  rclcpp
  rclcpp_components
  sensor_msgs
  std_srvs
  tf2_ros
  visualization_msgs
)
target_link_libraries(fast_livo_component
  fast_livo_ros2_common
  fast_livo_core::fast_livo_core
)
rclcpp_components_register_node(fast_livo_component
  PLUGIN "fast_livo_ros2::LivoNode"
  EXECUTABLE fast_livo_node
)

add_executable(fast_livo_offline src/offline_runner.cpp)
ament_target_dependencies(fast_livo_offline
  livox_ros_driver2
  rclcpp
  rosbag2_cpp
  rosbag2_storage
  sensor_msgs
)
target_link_libraries(fast_livo_offline
  fast_livo_ros2_common
  fast_livo_core::fast_livo_core
)

install(TARGETS fast_livo_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(TARGETS fast_livo_offline
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY config launch rviz DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_ros2_config_and_conversions
    test/test_config_and_conversions.cpp
  )
  target_link_libraries(test_ros2_config_and_conversions
    fast_livo_ros2_common
    ament_index_cpp::ament_index_cpp
  )
  ament_target_dependencies(test_ros2_config_and_conversions
    pcl_conversions
    rclcpp
  )

  ament_add_gtest(test_livo_node_smoke
    test/test_livo_node_smoke.cpp
    TIMEOUT 60
  )
  target_link_libraries(test_livo_node_smoke
    fast_livo_component
    fast_livo_ros2_common
    ament_index_cpp::ament_index_cpp
  )
  ament_target_dependencies(test_livo_node_smoke
    image_transport
    nav_msgs
    rclcpp
    sensor_msgs
    std_srvs
    tf2_ros
    visualization_msgs
  )
endif()

ament_package()
