cmake_minimum_required(VERSION 3.8)
project(stonefish_ros2 VERSION 1.6.0)

if(POLICY CMP0074)
  cmake_policy(SET CMP0074 NEW)
endif()
if(POLICY CMP0144)
  cmake_policy(SET CMP0144 NEW)
  set(CMAKE_POLICY_DEFAULT_CMP0144 NEW)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(std_srvs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(vision_msgs REQUIRED)
find_package(rosgraph_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(image_transport REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(stonefish_vendor REQUIRED)
find_package(Stonefish REQUIRED 1.6.0)
find_package(PkgConfig REQUIRED)
pkg_check_modules(TURBOJPEG REQUIRED IMPORTED_TARGET libturbojpeg) # JPEG compression of camera images

# messages
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Int32Stamped.msg"
  "msg/BeaconInfo.msg"
  "msg/NEDPose.msg"
  "msg/INS.msg"
  "msg/DVLBeam.msg"
  "msg/DVL.msg"
  "msg/ThrusterState.msg"
  "msg/DebugPhysics.msg"
  "msg/Event.msg"
  "msg/EventArray.msg"
  "srv/SonarSettings.srv"
  "srv/SonarSettings2.srv"
  "srv/Respawn.srv"
  "srv/Step.srv"
  DEPENDENCIES std_msgs std_srvs geometry_msgs
)
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} rosidl_typesupport_cpp)

find_package(PCL REQUIRED COMPONENTS common) # Interferes with rosidl_generate_interfaces and thus has to be called after

# define libraries
add_library(stonefish_ros2_interface SHARED
  src/${PROJECT_NAME}/ROS2ConsoleSimulationApp.cpp
  src/${PROJECT_NAME}/ROS2GraphicalSimulationApp.cpp
  src/${PROJECT_NAME}/ROS2SimulationManager.cpp
  src/${PROJECT_NAME}/ROS2ScenarioParser.cpp
  src/${PROJECT_NAME}/ROS2Interface.cpp
)
target_link_libraries(stonefish_ros2_interface PUBLIC Stonefish::Stonefish "${cpp_typesupport_target}")
target_include_directories(stonefish_ros2_interface PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_include_directories(stonefish_ros2_interface SYSTEM PRIVATE ${PCL_INCLUDE_DIRS})
target_compile_options(stonefish_ros2_interface PRIVATE ${PCL_DEFINITIONS})
target_link_libraries(stonefish_ros2_interface PRIVATE ${PCL_LIBRARIES} PkgConfig::TURBOJPEG)
target_link_libraries(stonefish_ros2_interface PUBLIC
  rclcpp::rclcpp
  ament_index_cpp::ament_index_cpp
  std_srvs::std_srvs
  geometry_msgs::geometry_msgs
  nav_msgs::nav_msgs
  visualization_msgs::visualization_msgs
  sensor_msgs::sensor_msgs
  vision_msgs::vision_msgs
  rosgraph_msgs::rosgraph_msgs
  pcl_conversions::pcl_conversions
  image_transport::image_transport
  tf2::tf2
  tf2_ros::tf2_ros
)
ament_export_targets(stonefish_ros2_interface_export HAS_LIBRARY_TARGET)
ament_export_libraries(stonefish_ros2_interface)
ament_export_include_directories(include)
ament_export_dependencies(
  rclcpp
  ament_index_cpp
  std_srvs
  geometry_msgs
  nav_msgs
  visualization_msgs
  sensor_msgs
  vision_msgs
  rosgraph_msgs
  pcl_conversions
  image_transport
  tf2
  tf2_ros
  stonefish_vendor
  Stonefish
  PCL
)

# define exacutables
add_executable(stonefish_simulator src/stonefish_simulator.cpp)
target_link_libraries(stonefish_simulator stonefish_ros2_interface)

add_executable(stonefish_simulator_nogpu src/stonefish_simulator_nogpu.cpp)
target_link_libraries(stonefish_simulator_nogpu stonefish_ros2_interface)

# installation
install(
  TARGETS stonefish_ros2_interface
  EXPORT stonefish_ros2_interface_export
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(
  DIRECTORY include/
  DESTINATION include
)
install(
  TARGETS stonefish_simulator stonefish_simulator_nogpu
  DESTINATION lib/${PROJECT_NAME}
)
install(
  DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
