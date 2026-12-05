cmake_minimum_required(VERSION 3.16)
if(NOT AUTO_AIM_WITH_ALGO)
  return()
endif()
find_package(Ceres QUIET)
if(NOT Ceres_FOUND)
  message(STATUS "auto_buff: skipped (Ceres not found)")
  return()
endif()

add_library(auto_buff OBJECT 
    buff_type.cpp
    buff_detector.cpp
    buff_solver.cpp
    buff_aimer.cpp
    buff_target.cpp
    yolo11_buff.cpp
)

target_include_directories(auto_buff PUBLIC ${CMAKE_SOURCE_DIR})
target_link_libraries(auto_buff auto_aim_algo ${CERES_LIBRARIES})
if(TARGET OmniScope::Cpp)
  target_link_libraries(auto_buff OmniScope::Cpp)
endif()
if(NOT NX)
  target_link_libraries(auto_buff openvino::runtime)
endif()