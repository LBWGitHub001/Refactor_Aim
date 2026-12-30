cmake_minimum_required(VERSION 3.16)

find_package(yaml-cpp REQUIRED)

add_library(tools STATIC
  img_tools.cpp
  math_tools.cpp
  ${CMAKE_SOURCE_DIR}/modules/params/param_store.cpp
)

target_include_directories(tools PUBLIC ${CMAKE_SOURCE_DIR})
target_compile_definitions(tools PUBLIC SP_PROJECT_SOURCE_DIR="${CMAKE_SOURCE_DIR}")
target_link_libraries(tools PUBLIC yaml-cpp Eigen3::Eigen)
if(TARGET OmniScope::Cpp)
  target_link_libraries(tools PUBLIC OmniScope::Cpp)
  target_compile_definitions(tools PUBLIC AUTO_AIM_WITH_OMNISCOPE=1)
endif()
if(OpenCV_FOUND)
  target_link_libraries(tools PUBLIC ${OpenCV_LIBS})
endif()

add_executable(param_check param_check.cpp)
target_include_directories(param_check PRIVATE ${CMAKE_SOURCE_DIR})
target_link_libraries(param_check PRIVATE tools)
