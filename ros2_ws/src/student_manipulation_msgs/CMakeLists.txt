cmake_minimum_required(VERSION 3.8)
project(student_manipulation_msgs)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(moveit_msgs REQUIRED)

add_message_files(
  FILES
  Grasp.msg
  GraspPlan.msg
  ObjectArray.msg
)

add_service_files(
  FILES
  PlanGraspObject.srv
  PlanDropObject.srv
  PlanMoveToPose.srv
)

generate_messages(
  DEPENDENCIES
  geometry_msgs
  moveit_msgs
)

install(DIRECTORY
  launch
  msg
  srv
  resource
  .)
ament_package()
