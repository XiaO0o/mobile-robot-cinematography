cmake_minimum_required(VERSION 3.0.2)
project(bodyreader)

add_compile_options(-std=c++14)

find_package(catkin REQUIRED COMPONENTS
  roscpp std_msgs geometry_msgs sensor_msgs nav_msgs trajectory_msgs visualization_msgs
  angles tf2 tf2_ros tf2_geometry_msgs moveit_ros_planning_interface
  image_transport cv_bridge message_generation)
find_package(OpenCV REQUIRED)

add_message_files(FILES bodyposture.msg)
generate_messages(DEPENDENCIES std_msgs)
catkin_package(INCLUDE_DIRS include CATKIN_DEPENDS roscpp std_msgs message_runtime)

include_directories(include ${catkin_INCLUDE_DIRS} ${OpenCV_INCLUDE_DIRS})

foreach(node advanced_cinematography arm_camera_recorder)
  add_executable(${node} src/${node}.cpp)
  add_dependencies(${node} ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
  target_link_libraries(${node} ${catkin_LIBRARIES} ${OpenCV_LIBRARIES})
endforeach()

if(CATKIN_ENABLE_TESTING)
  catkin_add_gtest(test_shot_math test/test_shot_math.cpp)
endif()
