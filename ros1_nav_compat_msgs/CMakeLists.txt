cmake_minimum_required(VERSION 3.8)
project(ros1_nav_compat_msgs)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/GoalID.msg"
  "msg/GoalStatus.msg"
  "msg/GoalStatusArray.msg"
  "msg/MoveBaseGoal.msg"
  "msg/MoveBaseFeedback.msg"
  "msg/MoveBaseResult.msg"
  "msg/MoveBaseActionGoal.msg"
  "msg/MoveBaseActionFeedback.msg"
  "msg/MoveBaseActionResult.msg"
  DEPENDENCIES std_msgs geometry_msgs builtin_interfaces
)


ament_package()
