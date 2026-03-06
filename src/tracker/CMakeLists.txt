cmake_minimum_required(VERSION 3.8)
project(autoware_tracker)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_BUILD_TYPE "Release")
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_FLAGS_RELEASE "-O3 -Wall -g -pthread")

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_sensor_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(image_transport REQUIRED)
find_package(rosidl_default_generators REQUIRED)

find_package(OpenMP)
find_package(OpenCV REQUIRED)
find_package(Eigen3 QUIET)
find_package(PCL REQUIRED)
find_package(hric_msgs REQUIRED)

# Generate messages
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Centroids.msg"
  "msg/CloudCluster.msg"
  "msg/CloudClusterArray.msg"
  "msg/DetectedObject.msg"
  "msg/DetectedObjectArray.msg"
  "msg/TrajectoryPoint.msg"
  DEPENDENCIES
    geometry_msgs
    sensor_msgs
    std_msgs
)

rosidl_get_typesupport_target(cpp_typesupport_target
  ${PROJECT_NAME} rosidl_typesupport_cpp)

######### visualize_detected_objects executable  #########
add_executable(visualize_detected_objects
    src/detected_objects_visualizer/visualize_detected_objects_main.cpp
    src/detected_objects_visualizer/visualize_detected_objects.cpp
)
ament_target_dependencies(visualize_detected_objects
  rclcpp
  std_msgs
  sensor_msgs
  geometry_msgs
  visualization_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  tf2_sensor_msgs
  cv_bridge
  image_transport
  hric_msgs
  pcl_conversions
)
target_link_libraries(visualize_detected_objects ${OpenCV_LIBRARIES} ${EIGEN3_LIBRARIES})
target_link_libraries(visualize_detected_objects "${cpp_typesupport_target}" ${PCL_LIBRARIES}) 

########### imm_ukf_pda executable  #########
add_executable(imm_ukf_pda
    src/lidar_imm_ukf_pda_track/imm_ukf_pda_main.cpp
    src/lidar_imm_ukf_pda_track/imm_ukf_pda.h
    src/lidar_imm_ukf_pda_track/imm_ukf_pda.cpp
    src/lidar_imm_ukf_pda_track/ukf.cpp
    src/lidar_imm_ukf_pda_track/util.cpp
)
ament_target_dependencies(imm_ukf_pda
  rclcpp
  std_msgs
  sensor_msgs
  geometry_msgs
  visualization_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  pcl_conversions
  hric_msgs
)
target_include_directories(imm_ukf_pda PUBLIC ${PCL_INCLUDE_DIRS})
target_link_libraries(imm_ukf_pda "${cpp_typesupport_target}" ${PCL_LIBRARIES})

######### naive motion predict  #########
add_executable(naive_motion_predict
    src/naive_motion_predict/naive_motion_predict_node.cpp
    src/naive_motion_predict/naive_motion_predict.cpp
)
ament_target_dependencies(naive_motion_predict
  rclcpp
  std_msgs
  sensor_msgs
  geometry_msgs
  visualization_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  pcl_conversions
  hric_msgs
)
target_include_directories(naive_motion_predict PUBLIC ${PCL_INCLUDE_DIRS})
target_link_libraries(naive_motion_predict "${cpp_typesupport_target}" ${PCL_LIBRARIES})


# Install executables
install(TARGETS
  visualize_detected_objects
  imm_ukf_pda
  naive_motion_predict
  DESTINATION lib/${PROJECT_NAME}
)

# Install launch files
install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}/
)

# Install config files
install(DIRECTORY
  config
  DESTINATION share/${PROJECT_NAME}/
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
