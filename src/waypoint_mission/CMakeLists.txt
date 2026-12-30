cmake_minimum_required(VERSION 3.0.2)
project(waypoint_mission)

add_compile_options(-std=c++14 -Wall -Wextra)

find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  local_planner
  message_generation
  nav_msgs
  roscpp
  std_msgs
  tf2
  visualization_msgs
)

add_message_files(FILES
  MissionRunPermission.msg
  MissionStatus.msg
  MotionGateState.msg
)
add_service_files(FILES
  MissionCommand.srv
  PlanRoute.srv
)
generate_messages(DEPENDENCIES geometry_msgs std_msgs)

catkin_package(
  INCLUDE_DIRS include
  CATKIN_DEPENDS geometry_msgs local_planner message_runtime nav_msgs roscpp std_msgs tf2 visualization_msgs
)

include_directories(include ${catkin_INCLUDE_DIRS})

add_executable(waypointMissionManager src/waypointMissionManager.cpp)
add_dependencies(waypointMissionManager ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
target_link_libraries(waypointMissionManager ${catkin_LIBRARIES})

add_executable(routePlanner src/routePlanner.cpp)
add_dependencies(routePlanner ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
target_link_libraries(routePlanner ${catkin_LIBRARIES})

install(TARGETS waypointMissionManager routePlanner
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
)
catkin_install_python(PROGRAMS scripts/mission_command.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

if(CATKIN_ENABLE_TESTING)
  catkin_add_gtest(mission_core_test test/mission_core_test.cpp)
  catkin_add_gtest(route_core_test test/route_core_test.cpp)
endif()
