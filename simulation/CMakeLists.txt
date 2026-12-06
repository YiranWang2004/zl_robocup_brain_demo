cmake_minimum_required(VERSION 3.16)
project(z01_sim_client LANGUAGES C CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
get_filename_component(ROOT "${CMAKE_CURRENT_LIST_DIR}/.." ABSOLUTE)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
find_package(yaml-cpp REQUIRED)
find_package(Threads REQUIRED)
find_package(OpenCV REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(LibXml2 REQUIRED)
set(BTCPP_EXAMPLES OFF CACHE BOOL "" FORCE)
set(BTCPP_UNIT_TESTS OFF CACHE BOOL "" FORCE)
set(BTCPP_BUILD_TOOLS OFF CACHE BOOL "" FORCE)
set(BTCPP_GROOT_INTERFACE OFF CACHE BOOL "" FORCE)
set(BTCPP_SQLITE_LOGGING OFF CACHE BOOL "" FORCE)
set(BUILD_TESTING OFF CACHE BOOL "" FORCE)
include(FetchContent)
if(POLICY CMP0135)
  cmake_policy(SET CMP0135 NEW)
endif()
set(local_btcpp "${CMAKE_CURRENT_LIST_DIR}/.local/deps/behaviortree_cpp")
if(NOT FETCHCONTENT_SOURCE_DIR_BEHAVIORTREE_CPP AND EXISTS "${local_btcpp}/CMakeLists.txt")
  set(FETCHCONTENT_SOURCE_DIR_BEHAVIORTREE_CPP "${local_btcpp}")
endif()
# BehaviorTree.CPP 4.7.2, commit 1296e8d.
FetchContent_Declare(behaviortree_cpp
  URL https://codeload.github.com/BehaviorTree/BehaviorTree.CPP/tar.gz/1296e8dc0aa8c1389ac1dd3f8b726aca0a6bf5e2
  URL_HASH SHA256=e3b20c296e9b8f946f27f95028d647f4015a80728d309840cc2da73dfaecb41a
  TLS_VERIFY TRUE)
FetchContent_MakeAvailable(behaviortree_cpp)
set(ADAPTER ${CMAKE_CURRENT_LIST_DIR}/adapter)
add_library(rclcpp_shim STATIC ${ADAPTER}/ros2_shim/src/rclcpp_shim.cpp)
target_include_directories(rclcpp_shim PUBLIC ${ADAPTER}/ros2_shim/include)
target_link_libraries(rclcpp_shim PUBLIC yaml-cpp Threads::Threads)
set_target_properties(rclcpp_shim PROPERTIES POSITION_INDEPENDENT_CODE ON)
file(GLOB BRAIN_SOURCES ${ROOT}/src/brain/src/*.cpp ${ROOT}/src/brain/src/robot_io/*.cpp)
list(FILTER BRAIN_SOURCES EXCLUDE REGEX "/main\\.cpp$")
add_library(brain_core STATIC ${BRAIN_SOURCES})
target_include_directories(brain_core PUBLIC ${ROOT}/src/brain/include ${EIGEN3_INCLUDE_DIRS} ${OpenCV_INCLUDE_DIRS})
target_link_libraries(brain_core PUBLIC rclcpp_shim behaviortree_cpp ${OpenCV_LIBS})
target_compile_options(brain_core PRIVATE -Wno-narrowing -Wno-deprecated-declarations)
add_library(sim_comms STATIC ${ADAPTER}/sim/src/sexpr.cpp ${ADAPTER}/sim/src/connection.cpp ${ADAPTER}/sim/src/perceptions.cpp
            ${ADAPTER}/sim/src/rgbd_frame.cpp)
target_include_directories(sim_comms PUBLIC ${ADAPTER}/sim/include)
enable_testing()
foreach(t sexpr timing)
 add_executable(${t}_test ${ADAPTER}/sim/test/${t}_test.cpp)
 target_link_libraries(${t}_test PRIVATE sim_comms)
 target_compile_options(${t}_test PRIVATE -UNDEBUG)
 add_test(NAME ${t} COMMAND ${t}_test)
endforeach()

add_library(z01_motion STATIC ${ADAPTER}/sim/src/z01_policy.cpp)
target_include_directories(z01_motion PUBLIC ${ADAPTER}/sim/include)
target_link_libraries(z01_motion PUBLIC yaml-cpp Threads::Threads)

add_library(z01_bridge STATIC ${ADAPTER}/sim/src/z01_bridge.cpp ${ADAPTER}/sim/src/game_controller.cpp
            ${ADAPTER}/sim/src/camera_model.cpp)
target_link_libraries(z01_bridge PUBLIC brain_core z01_motion sim_comms PRIVATE LibXml2::LibXml2)
add_executable(run_player ${ADAPTER}/run_player.cpp)
target_compile_definitions(run_player PRIVATE Z01_ASSETS_DIR="${ROOT}")
target_link_libraries(run_player PRIVATE z01_bridge)

target_include_directories(z01_bridge PRIVATE ${CMAKE_CURRENT_LIST_DIR}/.local/motion/include)
target_link_libraries(z01_bridge PUBLIC ${CMAKE_CURRENT_LIST_DIR}/.local/motion/librobot_common.a)
add_executable(bridge_test ${ADAPTER}/sim/test/bridge_test.cpp)
target_link_libraries(bridge_test PRIVATE z01_bridge)
target_compile_options(bridge_test PRIVATE -UNDEBUG)
add_test(NAME z01_bridge COMMAND bridge_test ${CMAKE_CURRENT_LIST_DIR}/.local/motion ${ROOT})
add_executable(field_test ${ADAPTER}/sim/test/field_test.cpp)
target_include_directories(field_test PRIVATE ${ADAPTER}/sim/include ${ROOT}/src/brain/include ${EIGEN3_INCLUDE_DIRS})
target_link_libraries(field_test PRIVATE rclcpp_shim ${OpenCV_LIBS})
target_include_directories(field_test PRIVATE ${OpenCV_INCLUDE_DIRS})
target_compile_options(field_test PRIVATE -UNDEBUG)
add_test(NAME field_layout COMMAND field_test)

add_executable(server_game_state_test ${ADAPTER}/sim/test/server_game_state_test.cpp)
target_link_libraries(server_game_state_test PRIVATE z01_bridge)
target_compile_options(server_game_state_test PRIVATE -UNDEBUG)
add_test(NAME server_game_state COMMAND server_game_state_test)

option(Z01_RGBD_VISION "Reuse the Z01 robot's VisionNode through the native client's message shim" OFF)
if(Z01_RGBD_VISION)
    find_package(PCL REQUIRED COMPONENTS common filters segmentation visualization)
    find_path(ONNXRUNTIME_INCLUDE_DIRS onnxruntime_cxx_api.h
              PATH_SUFFIXES onnxruntime onnxruntime/core/session)
    find_library(ONNXRUNTIME_LIBRARIES NAMES onnxruntime)
    if(NOT ONNXRUNTIME_INCLUDE_DIRS OR NOT ONNXRUNTIME_LIBRARIES)
        message(FATAL_ERROR "RGB-D competition requires the ONNX Runtime C++ headers and library")
    endif()
    set(VISION "${ROOT}/src/vision")
    # Preserve the upstream shared-library boundary between pose estimation
    # and VisionNode. Both translation units use the upstream misc helpers.
    add_library(z01_vision_geometry SHARED
        ${VISION}/src/base/intrin.cpp ${VISION}/src/base/pose.cpp
        ${VISION}/src/base/pointcloud_process.cpp ${VISION}/src/base/data_syncer.cpp
        ${VISION}/src/pose_estimator/pose_estimator.cpp)
    target_include_directories(z01_vision_geometry PUBLIC ${VISION}/include PRIVATE ${PCL_INCLUDE_DIRS})
    target_link_libraries(z01_vision_geometry PUBLIC rclcpp_shim ${OpenCV_LIBS} Eigen3::Eigen
        PRIVATE ${PCL_LIBRARIES})

    add_library(z01_vision STATIC
        ${VISION}/src/vision_node.cpp ${VISION}/src/img_bridge.cpp
        ${VISION}/src/vision_run_log.cpp
        ${VISION}/src/model/detector.cc ${VISION}/src/model/segmentor.cc
        ${VISION}/src/model/onnx/detection_impl.cpp ${VISION}/src/model/onnx/segmentation_impl.cpp)
    target_include_directories(z01_vision PUBLIC ${VISION}/include
        PRIVATE ${ONNXRUNTIME_INCLUDE_DIRS} ${PCL_INCLUDE_DIRS})
    target_compile_definitions(z01_vision PRIVATE NO_CUDA Z01_ASSETS_DIR="${ROOT}")
    target_link_libraries(z01_vision PUBLIC z01_vision_geometry PRIVATE ${ONNXRUNTIME_LIBRARIES})
    target_compile_definitions(run_player PRIVATE Z01_RGBD_VISION=1)
    target_link_libraries(run_player PRIVATE z01_vision)
endif()
