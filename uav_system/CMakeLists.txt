cmake_minimum_required(VERSION 3.8)
project(uav_system)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/SourceStatus.msg"
  "msg/SystemStatus.msg"
  "msg/EvStatus.msg"
  DEPENDENCIES std_msgs
)

ament_export_dependencies(rosidl_default_runtime)

# Install uav_core (regular Python package; also registers PYTHONPATH hook & PYTHON_INSTALL_DIR)
ament_python_install_package(uav_core PACKAGE_DIR src/support/uav_core)

# Install PEP 420 namespace domain packages into PYTHON_INSTALL_DIR
foreach(ns_pkg mission_executor flight_supervisor control_backend)
  install(DIRECTORY src/${ns_pkg}/
    DESTINATION "${PYTHON_INSTALL_DIR}/${ns_pkg}"
    FILES_MATCHING PATTERN "*.py" PATTERN "__pycache__" EXCLUDE
  )
endforeach()

# Install ROS 2 executable nodes and helper scripts
install(PROGRAMS
  scripts/prepare_px4.py
  src/state_source_manager/state_source_manager.py
  src/state_adapter/state_adapter.py
  src/flight_supervisor/flight_supervisor_node.py
  src/flight_supervisor/px4_ev_observer.py
  src/control_backend/px4_backend.py
  src/mission_executor/mission_executor_node.py
  test/mock_state_source.py
  DESTINATION lib/${PROJECT_NAME}
)

# Install config, launch, and script-only mission plugins
install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY src/mission/
  DESTINATION share/${PROJECT_NAME}/src/mission
  FILES_MATCHING PATTERN "*.py" PATTERN "__pycache__" EXCLUDE
)

ament_package()
