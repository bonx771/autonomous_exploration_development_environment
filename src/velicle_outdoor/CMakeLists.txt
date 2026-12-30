cmake_minimum_required(VERSION 3.0.2)
project(velicle_outdoor)

add_compile_options(-std=c++14 -Wall -Wextra -Wpedantic)

find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  nav_msgs
  pcl_ros
  roscpp
  sensor_msgs
  std_msgs
  std_srvs
  tf
  tf2
  tf2_geometry_msgs
  tf2_ros
  waypoint_mission
)

find_package(PCL REQUIRED)

catkin_package(
  CATKIN_DEPENDS
    geometry_msgs
    nav_msgs
    pcl_ros
    roscpp
    sensor_msgs
    std_msgs
    std_srvs
    tf
    tf2
    tf2_geometry_msgs
    tf2_ros
    waypoint_mission
)

include_directories(
  ${catkin_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
)

add_executable(outdoorSensorInterface src/outdoorSensorInterface.cpp)
target_link_libraries(outdoorSensorInterface ${catkin_LIBRARIES} ${PCL_LIBRARIES})

add_executable(cmdVelSafetyBridge src/cmdVelSafetyBridge.cpp)
add_dependencies(cmdVelSafetyBridge ${catkin_EXPORTED_TARGETS})
target_link_libraries(cmdVelSafetyBridge ${catkin_LIBRARIES})

install(TARGETS outdoorSensorInterface cmdVelSafetyBridge
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY config launch log maps rviz urdf world
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

if(CATKIN_ENABLE_TESTING)
  find_package(rostest REQUIRED)
  # Real nodes against a simulated Warthog, on a private ROS master.
  foreach(scenario flow safety obstacle slope route route_blocked)
    add_rostest(test/mission_system.test ARGS scenario:=${scenario}
                DEPENDENCIES cmdVelSafetyBridge outdoorSensorInterface)
  endforeach()
endif()

