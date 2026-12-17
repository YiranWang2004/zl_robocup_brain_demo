cmake_minimum_required(VERSION 3.22)
project(z01_rcss LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
include(CTest)
find_package(Threads REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(behaviortree_cpp REQUIRED CONFIG)
# Only the native vision modules used for live inference are linked here.
find_path(OPENCV_INCLUDE opencv2/opencv.hpp PATH_SUFFIXES opencv4 REQUIRED)
find_path(PCL_INCLUDE pcl/point_cloud.h PATH_SUFFIXES pcl-1.15 pcl-1.14 pcl-1.13 pcl-1.12 REQUIRED)
find_path(VTK_INCLUDE vtkSmartPointer.h PATH_SUFFIXES vtk-9.5 vtk-9.4 vtk-9.3 vtk-9.2 vtk-9.1 REQUIRED)
get_filename_component(ROOT "${CMAKE_CURRENT_SOURCE_DIR}/.." ABSOLUTE)
set(BRAIN "${ROOT}/src/brain")
set(VISION "${ROOT}/src/vision")
option(Z01_TENSORRT "Use prebuilt TensorRT FP16 engines for both simulation vision models" OFF)
set(ONNXRUNTIME_LIBRARY "" CACHE FILEPATH "External libonnxruntime.so (optional)")
set(ONNXRUNTIME_INCLUDE_DIR "" CACHE PATH "Headers corresponding to the external ONNX Runtime")
# TensorRT uses the bundled CPU library only for Ort::Value tensor storage.
if(Z01_TENSORRT OR (NOT ONNXRUNTIME_LIBRARY AND NOT ONNXRUNTIME_INCLUDE_DIR))
  set(ORT "${CMAKE_CURRENT_BINARY_DIR}/onnxruntime-linux-x64-1.23.2")
  if(NOT EXISTS "${ORT}/lib/libonnxruntime.so")
    file(ARCHIVE_EXTRACT INPUT "${ROOT}/third_party/onnxruntime/onnxruntime-linux-x64-1.23.2.tgz"
         DESTINATION "${CMAKE_CURRENT_BINARY_DIR}")
  endif()
  set(ONNXRUNTIME_LIBRARY "${ORT}/lib/libonnxruntime.so")
  set(ONNXRUNTIME_INCLUDE_DIR "${ORT}/include")
elseif(NOT EXISTS "${ONNXRUNTIME_LIBRARY}" OR NOT EXISTS "${ONNXRUNTIME_INCLUDE_DIR}/onnxruntime_cxx_api.h")
  message(FATAL_ERROR "Supply both ONNXRUNTIME_LIBRARY and ONNXRUNTIME_INCLUDE_DIR")
endif()
add_library(ros2_shim SHARED adapter/ros2_shim/src/rclcpp_shim.cpp)
target_include_directories(ros2_shim PUBLIC adapter/ros2_shim/include)
target_compile_definitions(ros2_shim PUBLIC Z01_ASSETS_DIR="${ROOT}")
target_link_libraries(ros2_shim PUBLIC Threads::Threads yaml-cpp)

add_library(native_brain STATIC
  ${BRAIN}/src/brain.cpp ${BRAIN}/src/brain_config.cpp ${BRAIN}/src/brain_tree.cpp
  ${BRAIN}/src/brain_communication.cpp ${BRAIN}/src/brain_log.cpp ${BRAIN}/src/brain_data.cpp
  ${BRAIN}/src/locator.cpp ${BRAIN}/src/robot_client.cpp ${BRAIN}/src/visualization_publisher.cpp
  ${BRAIN}/src/robot_io/ball_fwd.cpp ${BRAIN}/src/robot_io/zl_io.cpp ${BRAIN}/src/robot_io/kick_targets.cpp)
target_include_directories(native_brain PUBLIC ${BRAIN}/include ${OPENCV_INCLUDE})
target_link_libraries(native_brain PUBLIC ros2_shim Eigen3::Eigen BT::behaviortree_cpp
                      opencv_core opencv_imgproc opencv_imgcodecs)
target_compile_options(native_brain PRIVATE -Wno-narrowing)

# Mirror the real build's shared library boundaries. misc_utils.hpp is
# compiled by both pose_estimator.cpp and vision_node.cpp.
get_filename_component(VTK_SUFFIX "${VTK_INCLUDE}" NAME)
string(REPLACE "vtk-" "" VTK_VERSION "${VTK_SUFFIX}")
add_library(soccer_vision_base SHARED
  ${VISION}/src/base/intrin.cpp ${VISION}/src/base/pose.cpp
  ${VISION}/src/base/data_syncer.cpp ${VISION}/src/base/pointcloud_process.cpp)
target_include_directories(soccer_vision_base PUBLIC ${VISION}/include ${VISION}/thirdparty/include
                           ${OPENCV_INCLUDE} PRIVATE ${PCL_INCLUDE} ${VTK_INCLUDE})
target_link_libraries(soccer_vision_base PUBLIC ros2_shim Eigen3::Eigen opencv_core opencv_imgproc
  opencv_calib3d PRIVATE pcl_common pcl_filters pcl_search pcl_kdtree pcl_segmentation
  pcl_sample_consensus pcl_visualization vtkCommonCore-${VTK_VERSION} vtkRenderingCore-${VTK_VERSION}
  vtkRenderingLOD-${VTK_VERSION})
add_library(soccer_vision_pose_estimator SHARED ${VISION}/src/pose_estimator/pose_estimator.cpp)
target_include_directories(soccer_vision_pose_estimator PRIVATE ${PCL_INCLUDE} ${VTK_INCLUDE})
target_link_libraries(soccer_vision_pose_estimator PUBLIC soccer_vision_base)
# Keep the robot's ONNX sources and their delivery checksums intact. Only
# the simulation GPU target needs a different session inside these wrappers.
set(WRAPPERS "${VISION}")
if(Z01_TENSORRT)
  find_program(PATCH_EXECUTABLE patch REQUIRED)
  set(WRAPPERS "${CMAKE_CURRENT_BINARY_DIR}/trt-vision")
  set(TRT_PATCH "${CMAKE_CURRENT_SOURCE_DIR}/adapter/tensorrt.patch")
  set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${TRT_PATCH}")
  foreach(model detection segmentation)
    foreach(file "include/soccer_vision/model/onnx/${model}_impl.h" "src/model/onnx/${model}_impl.cpp")
      configure_file("${VISION}/${file}" "${WRAPPERS}/${file}" @ONLY NEWLINE_STYLE UNIX)
    endforeach()
  endforeach()
  execute_process(COMMAND "${PATCH_EXECUTABLE}" -p1 --batch --forward --fuzz=0 --ignore-whitespace
    WORKING_DIRECTORY "${WRAPPERS}" INPUT_FILE "${TRT_PATCH}" COMMAND_ERROR_IS_FATAL ANY)
endif()

add_library(native_vision STATIC
  ${VISION}/src/vision_node.cpp ${VISION}/src/vision_run_log.cpp ${VISION}/src/img_bridge.cpp
  ${VISION}/src/model/detector.cc ${VISION}/src/model/segmentor.cc
  ${WRAPPERS}/src/model/onnx/detection_impl.cpp ${WRAPPERS}/src/model/onnx/segmentation_impl.cpp)
target_compile_definitions(native_vision PRIVATE NO_CUDA)
target_include_directories(native_vision PRIVATE ${PCL_INCLUDE} ${VTK_INCLUDE} ${ONNXRUNTIME_INCLUDE_DIR})
target_link_libraries(native_vision PUBLIC soccer_vision_pose_estimator PRIVATE
  ${ONNXRUNTIME_LIBRARY} opencv_imgcodecs opencv_highgui opencv_dnn)

add_library(rcss_protocol STATIC src/protocol.cpp src/placement.cpp src/camera.cpp)
target_include_directories(rcss_protocol PUBLIC src PRIVATE ${BRAIN}/include)
target_link_libraries(rcss_protocol PUBLIC ros2_shim Eigen3::Eigen)
target_compile_options(rcss_protocol PRIVATE -Wall -Wextra)

add_library(rcss_native STATIC src/native.cpp)
target_link_libraries(rcss_native PUBLIC native_brain native_vision rcss_protocol)
target_compile_options(rcss_native PRIVATE -Wno-narrowing)

if(Z01_TENSORRT)
  set(TRT_ROOT "" CACHE PATH "TensorRT 10 SDK")
  set(CUDA_ROOT "" CACHE PATH "CUDA 12 SDK")
  find_library(TRT_LIBRARY nvinfer PATHS "${TRT_ROOT}/lib" NO_DEFAULT_PATH NO_CACHE REQUIRED)
  find_library(CUDART_LIBRARY cudart PATHS "${CUDA_ROOT}/lib64" NO_DEFAULT_PATH NO_CACHE REQUIRED)
  target_sources(native_vision PRIVATE src/trt_session.cpp)
  target_include_directories(native_vision BEFORE PRIVATE "${WRAPPERS}/include" src)
  target_include_directories(native_vision SYSTEM PRIVATE "${TRT_ROOT}/include" "${CUDA_ROOT}/include")
  target_link_libraries(native_vision PRIVATE "${TRT_LIBRARY}" "${CUDART_LIBRARY}")
  target_compile_definitions(native_vision PRIVATE Z01_SIM_TRT)
  target_compile_definitions(rcss_native PUBLIC Z01_SIM_TRT
    PRIVATE Z01_ENGINE_DIR="${CMAKE_CURRENT_BINARY_DIR}/engines")
endif()

if(BUILD_TESTING)
  add_test(NAME engines COMMAND python3 -B "${CMAKE_CURRENT_SOURCE_DIR}/tests/engine_test.py")
  set(ZL_RUNTIME "$ENV{ZL_RUNTIME}" CACHE PATH "Optional external Z01 installation for policy tests")
  if(ZL_RUNTIME)
    add_test(NAME policy COMMAND python3 -B "${CMAKE_CURRENT_SOURCE_DIR}/tests/policy_test.py" "${ZL_RUNTIME}")
  endif()
  file(GLOB BRAIN_TESTS CONFIGURE_DEPENDS "${BRAIN}/test/test_*.cpp")
  foreach(source IN LISTS BRAIN_TESTS)
    get_filename_component(test_name "${source}" NAME_WE)
    add_executable(${test_name} "${source}")
    target_include_directories(${test_name} PRIVATE ${BRAIN}/include)
    target_link_libraries(${test_name} PRIVATE ros2_shim)
    target_compile_options(${test_name} PRIVATE -UNDEBUG)
    add_test(NAME ${test_name} COMMAND ${test_name})
  endforeach()
  foreach(test_name IN ITEMS protocol placement field camera)
    add_executable(${test_name}_test tests/${test_name}_test.cpp)
    target_include_directories(${test_name}_test PRIVATE ${BRAIN}/include)
    target_compile_options(${test_name}_test PRIVATE -UNDEBUG)
    target_link_libraries(${test_name}_test PRIVATE rcss_protocol)
    add_test(NAME ${test_name} COMMAND ${test_name}_test)
  endforeach()
  target_link_libraries(field_test PRIVATE native_brain)
  add_executable(probe tests/probe.cpp)
  target_link_libraries(probe PRIVATE rcss_protocol)
  add_executable(native_probe tests/native_probe.cpp)
  target_link_libraries(native_probe PRIVATE rcss_native)
endif()
add_library(rcss_motion STATIC src/motion.cpp)
target_link_libraries(rcss_motion PUBLIC rcss_protocol)
target_include_directories(rcss_motion PUBLIC ${BRAIN}/include)
if(BUILD_TESTING)
  add_executable(motion_probe tests/motion_probe.cpp)
  target_link_libraries(motion_probe PRIVATE rcss_motion)
endif()
add_executable(z01_player src/main.cpp)
target_link_libraries(z01_player PRIVATE rcss_motion rcss_native)
