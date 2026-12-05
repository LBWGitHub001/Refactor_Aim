cmake_minimum_required(VERSION 3.16)

find_package(yaml-cpp REQUIRED)

add_library(tools STATIC
  exiter.cpp
  img_tools.cpp
  math_tools.cpp
)

target_include_directories(tools PUBLIC ${CMAKE_SOURCE_DIR})
target_compile_definitions(tools PUBLIC SP_PROJECT_SOURCE_DIR="${CMAKE_SOURCE_DIR}")
target_link_libraries(tools PUBLIC yaml-cpp auto_aim::types)
if(TARGET OmniScope::Cpp)
  target_link_libraries(tools PUBLIC OmniScope::Cpp)
  target_compile_definitions(tools PUBLIC AUTO_AIM_WITH_OMNISCOPE=1)
endif()
if(OpenCV_FOUND)
  target_link_libraries(tools PUBLIC ${OpenCV_LIBS})
endif()
