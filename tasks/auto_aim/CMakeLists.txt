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
  solver.cpp
  aimer.cpp
  target.cpp
  tracker.cpp
  voter.cpp
  shooter.cpp
  kalman_markers.cpp
  planner/planner.cpp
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

if(AUTO_AIM_WITH_INFER)
  target_sources(auto_aim_algo PRIVATE
    classifier.cpp
    detector.cpp
    yolo.cpp
    yolos/yolov5.cpp
    yolos/yolov8.cpp
    yolos/yolo11.cpp
    yolos/yolotup.cpp
    multithread/mt_detector.cpp
  )
  if(NX)
    target_sources(auto_aim_algo PRIVATE trt_engine.cpp)
    target_link_libraries(auto_aim_algo PUBLIC rt_infer)
  else()
    target_link_libraries(auto_aim_algo PUBLIC openvino::runtime)
  endif()
endif()
