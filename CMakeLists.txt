cmake_minimum_required(VERSION 3.0.2)
project(social_navigation_bt)

# BehaviorTree.CPP v4
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  std_msgs
  geometry_msgs
  sensor_msgs
  actionlib
  move_base_msgs
  sound_play
  behaviortree_cpp
)

catkin_package(
  INCLUDE_DIRS include
  CATKIN_DEPENDS
    roscpp
    std_msgs
    geometry_msgs
    sensor_msgs
    actionlib
    move_base_msgs
    sound_play
    behaviortree_cpp
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
)

add_executable(social_nav_bt_node
  src/main.cpp
  src/stopbase.cpp
  src/ishumanapproaching.cpp
  src/ishumanstill.cpp
  src/movestraightback.cpp
  src/ishumaninregion.cpp
  src/isregionclear.cpp
  src/reversinarc.cpp
  src/rotateinplace.cpp
  src/playaudio.cpp
  src/isanyhumanpresent.cpp
)

target_link_libraries(social_nav_bt_node
  ${catkin_LIBRARIES}
)