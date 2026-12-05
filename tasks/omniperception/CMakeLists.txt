cmake_minimum_required(VERSION 3.16)

if(NOT AUTO_AIM_WITH_ALGO)
  return()
endif()

add_library(omniperception OBJECT
    decider.cpp
    perceptron.cpp
)
target_include_directories(omniperception PUBLIC ${CMAKE_SOURCE_DIR})
target_link_libraries(omniperception auto_aim::types)
if(TARGET OmniScope::Cpp)
  target_link_libraries(omniperception OmniScope::Cpp)
endif()
if(NOT NX)
  target_link_libraries(omniperception openvino::runtime)
endif()
