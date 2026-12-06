add_library(soccer_vision_pose_estimator SHARED pose_estimator.cpp)
target_link_libraries(soccer_vision_pose_estimator PUBLIC ${OpenCV_LIBRARIES}
                                                           ${YAML_CPP_LIBRARIES}
                                                           soccer_vision_base
                                                           yolov8_model)
install(TARGETS 
  soccer_vision_pose_estimator
  # DESTINATION lib/${PROJECT_NAME})
  DESTINATION lib)
