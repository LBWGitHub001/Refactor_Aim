cmake_minimum_required(VERSION 3.16)

find_package(yaml-cpp REQUIRED)

add_library(tools STATIC
  exiter.cpp
  extended_kalman_filter.cpp
  ransac_sine_fitter.cpp
  img_tools.cpp
  math_tools.cpp
  trajectory.cpp
  pid.cpp
  crc.cpp
)

target_include_directories(tools PUBLIC ${CMAKE_SOURCE_DIR})
target_compile_definitions(tools PUBLIC SP_PROJECT_SOURCE_DIR="${CMAKE_SOURCE_DIR}")
target_link_libraries(tools PUBLIC yaml-cpp auto_aim::types)
if(TARGET OmniScope::Cpp)
  target_link_libraries(tools PUBLIC OmniScope::Cpp)
endif()
if(OpenCV_FOUND)
  target_link_libraries(tools PUBLIC ${OpenCV_LIBS})
endif()
