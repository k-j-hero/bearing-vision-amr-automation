cmake_minimum_required(VERSION 3.8)
project(bearing_logistics)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(action_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/OperatorCmd.srv"
  "action/PrecisionDock.action"
  DEPENDENCIES action_msgs
)

ament_python_install_package(bearing_logistics_py)

install(PROGRAMS
  scripts/orchestrator_node.py
  scripts/twist_mux_node.py
  scripts/dobot_handover_node.py
  scripts/dobot_teach_cli.py
  scripts/precision_dock_node.py
  scripts/aruco_dock_detector_node.py
  scripts/tb3_cam_calibrate.py
  scripts/mes_bridge_node.py
  scripts/log_shipper_node.py
  scripts/sim_full_cell_node.py
  scripts/jetson_hil_bridge.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  config
  launch
  meshes
  urdf
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_bearing_logistics_core test)
endif()

ament_export_dependencies(rosidl_default_runtime)
ament_package()
