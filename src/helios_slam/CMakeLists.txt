cmake_minimum_required(VERSION 3.0.2)
project(helios_slam)

# Registration is far too slow for 20 Hz without optimisation.
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_FLAGS_RELEASE "-O3 -DNDEBUG")
add_compile_options(-std=c++14 -Wall -Wextra)

find_package(catkin REQUIRED COMPONENTS
  geometry_msgs nav_msgs rosbag roscpp sensor_msgs std_msgs std_srvs tf2_ros visualization_msgs)
find_package(Ceres REQUIRED)
find_package(OpenMP REQUIRED)
find_package(Threads REQUIRED)

catkin_package()

include_directories(include)
include_directories(SYSTEM ${catkin_INCLUDE_DIRS} ${CERES_INCLUDE_DIRS})

add_library(helios_slam_core STATIC src/core.cpp src/map2d.cpp)
target_link_libraries(helios_slam_core ${CERES_LIBRARIES} OpenMP::OpenMP_CXX)

add_executable(helios_slam_node src/node.cpp)
add_dependencies(helios_slam_node ${catkin_EXPORTED_TARGETS})
target_link_libraries(helios_slam_node helios_slam_core ${catkin_LIBRARIES} Threads::Threads)

add_executable(helios_slam_road src/road_tool.cpp)
target_link_libraries(helios_slam_road helios_slam_core)

add_executable(helios_slam_bag src/bag_tool.cpp)
target_link_libraries(helios_slam_bag helios_slam_core ${catkin_LIBRARIES})

if(CATKIN_ENABLE_TESTING)
  catkin_add_gtest(helios_slam_test test/core_test.cpp)
  target_link_libraries(helios_slam_test helios_slam_core)
endif()
