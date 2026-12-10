# Link the vendor's control libraries in a separate process. This keeps its
# real ROS message ABI separate from the client's ROS shim.
set(runtime_info "${CMAKE_SOURCE_DIR}/.local/motion/source.json")
if(NOT EXISTS "${runtime_info}")
  message(FATAL_ERROR "Import the Z01 runtime with python3 simulation/setup.py before configuring")
endif()
execute_process(
  COMMAND "${CMAKE_SOURCE_DIR}/.local/venv/bin/python" -c
          "import json,sys; print(json.load(open(sys.argv[1]))['runtime'])" "${runtime_info}"
  OUTPUT_VARIABLE vendor_runtime OUTPUT_STRIP_TRAILING_WHITESPACE RESULT_VARIABLE vendor_result)
if(NOT vendor_result EQUAL 0 OR NOT IS_DIRECTORY "${vendor_runtime}/install")
  message(FATAL_ERROR "Could not find the installed Z01 runtime from ${runtime_info}")
endif()
list(PREPEND CMAKE_PREFIX_PATH
  "${vendor_runtime}/install/robot_router" "${vendor_runtime}/install/robot_control"
  "${vendor_runtime}/install/robot_common" "${vendor_runtime}/install/robot_interfaces"
  "${vendor_runtime}/install/yesense_interface" "/opt/ros/humble")
if(NOT DEFINED Python3_EXECUTABLE AND EXISTS "/usr/bin/python3")
  set(Python3_EXECUTABLE "/usr/bin/python3")
endif()
find_package(robot_router REQUIRED CONFIG)
find_package(robot_control REQUIRED CONFIG)
add_executable(z01_motor_transport motor_transport.cpp)
set_target_properties(z01_motor_transport PROPERTIES RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}")
target_link_libraries(z01_motor_transport PRIVATE robot_router::robot_router robot_control::robot_control)
