cmake_minimum_required(VERSION 3.16)

if(NOT AUTO_AIM_WITH_ALGO)
  message(STATUS "tasks/auto_aim: skipped (AUTO_AIM_WITH_ALGO=OFF)")
  return()
endif()

add_subdirectory(planner/tinympc)
if(TARGET Eigen3::Eigen)
  target_link_libraries(tinympcstatic PUBLIC Eigen3::Eigen)
endif()

set(AUTO_AIM_CORE_SOURCES
  armor.cpp
  target.cpp
  target/extended_kalman_filter.cpp
  tracker/solver/solver.cpp
  tracker/tracker.cpp
  planner/planner.cpp
  planner/trajectory.cpp
)

add_library(auto_aim_algo STATIC ${AUTO_AIM_CORE_SOURCES})
add_library(auto_aim::algo ALIAS auto_aim_algo)

target_include_directories(auto_aim_algo PUBLIC ${CMAKE_SOURCE_DIR})
target_link_libraries(auto_aim_algo PUBLIC auto_aim::types tools tinympcstatic)
if(TARGET OmniScope::Cpp)
  target_link_libraries(auto_aim_algo PUBLIC OmniScope::Cpp)
endif()
if(OpenCV_FOUND)
  target_link_libraries(auto_aim_algo PUBLIC ${OpenCV_LIBS})
endif()
if(TARGET fmt::fmt)
  target_link_libraries(auto_aim_algo PUBLIC fmt::fmt)
endif()
if(TARGET nlohmann_json::nlohmann_json)
  target_link_libraries(auto_aim_algo PUBLIC nlohmann_json::nlohmann_json)
endif()

if(AUTO_AIM_WITH_INFER)
  target_sources(auto_aim_algo PRIVATE
    yolo.cpp
    yolo/classifier.cpp
    yolo/detector.cpp
    yolo/yolov5.cpp
    yolo/yolov8.cpp
    yolo/yolo11.cpp
    yolo/yolotup.cpp
  )
  if(NX)
    target_sources(auto_aim_algo PRIVATE yolo/trt_engine.cpp)
    target_link_libraries(auto_aim_algo PUBLIC rt_infer)
  else()
    target_link_libraries(auto_aim_algo PUBLIC openvino::runtime)
  endif()
endif()

if(TARGET OmniScope::Cpp AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../../modules/tracker/kalman_markers.cpp")
  target_sources(auto_aim_algo PRIVATE ${CMAKE_SOURCE_DIR}/modules/tracker/kalman_markers.cpp)
endif()
