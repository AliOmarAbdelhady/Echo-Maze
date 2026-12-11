cmake_minimum_required(VERSION 3.8)
project(echomaze_interfaces)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(action_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/CellObs.msg"
  "srv/CmdWheels.srv"
  "srv/SetAutonomy.srv"
  "srv/Realign.srv"
  "srv/ConfigureMaze.srv"
  "srv/AgentMotion.srv"
  "action/ExecutePrimitive.action"
  DEPENDENCIES action_msgs
)

ament_package()
