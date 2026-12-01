cmake_minimum_required(VERSION 3.8)
project(student_manipulation_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(moveit_msgs REQUIRED)

# msg/ObjectArray.msg is left out until ObjectEstimate.msg exists.
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Grasp.msg"
  "msg/GraspPlan.msg"
  "srv/ExecutePlannedTrajectory.srv"
  "srv/PlanDropObject.srv"
  "srv/PlanGraspObject.srv"
  "srv/PlanMoveToPose.srv"
  "srv/SetGripper.srv"
  DEPENDENCIES geometry_msgs moveit_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
