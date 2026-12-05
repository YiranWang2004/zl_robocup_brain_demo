message(STATUS "Builing Calibration")
if(NO_CUDA)
  message(STATUS "NO_CUDA is ON - skip calibration targets (requires Ceres)")
else()
  get_filename_component(LOCAL_DEPS "${PROJECT_SOURCE_DIR}/../../.local/deps" ABSOLUTE)
  set(LOCAL_ARM_CERES "${LOCAL_DEPS}/vision")
  if(CMAKE_SYSTEM_PROCESSOR STREQUAL "aarch64")
    list(INSERT CMAKE_PREFIX_PATH 0 "${LOCAL_ARM_CERES}")
  endif()
  find_package(Ceres 2.1 REQUIRED CONFIG)
  if(Ceres_DIR STREQUAL "${LOCAL_ARM_CERES}/lib/cmake/Ceres")
    install(DIRECTORY "${LOCAL_ARM_CERES}/lib/"
      DESTINATION lib
      FILES_MATCHING PATTERN "*.so*")
  endif()

  find_path(MUNKRES_INCLUDE_DIR munkres-cpp/munkres.h
    HINTS "${LOCAL_DEPS}/vision/include" "${LOCAL_DEPS}/munkres-cpp/src")
  if(NOT MUNKRES_INCLUDE_DIR)
    message(FATAL_ERROR "munkres-cpp headers not found; set MUNKRES_INCLUDE_DIR or follow the calibration dependencies in README.md")
  endif()

  add_library(robot_vision_calibration SHARED calibration.cpp
                                                board_detector
                                                )
  target_link_libraries(robot_vision_calibration PUBLIC ${OpenCV_LIBRARIES}
                                                          ${YAML_CPP_LIBRARIES}
                                                          robot_vision_base
                                                          Ceres::ceres
                                                          )

  add_executable(calibration_node calibration_node.cpp
                                  ../img_bridge.cpp)
  target_include_directories(calibration_node PRIVATE "${MUNKRES_INCLUDE_DIR}")

  target_link_libraries(calibration_node robot_vision_base
                                         robot_vision_pose_estimator
                                         yolov8_model
                                         robot_vision_calibration
                                         ${typesupport_target}
                                       )

  ament_target_dependencies(calibration_node
    rclcpp
  std_msgs
  sensor_msgs
  geometry_msgs
  image_transport
  builtin_interfaces
)

install(TARGETS calibration_node
  DESTINATION lib/${PROJECT_NAME})

install(TARGETS robot_vision_calibration
        DESTINATION lib)
endif()