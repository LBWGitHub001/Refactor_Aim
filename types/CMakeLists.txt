add_library(types INTERFACE)
add_library(auto_aim::types ALIAS types)

target_include_directories(types INTERFACE ${CMAKE_SOURCE_DIR})
target_compile_features(types INTERFACE cxx_std_17)

find_package(Eigen3 REQUIRED)
target_link_libraries(types INTERFACE Eigen3::Eigen)

if(OpenCV_FOUND)
  target_link_libraries(types INTERFACE ${OpenCV_LIBS})
  target_include_directories(types INTERFACE ${OpenCV_INCLUDE_DIRS})
endif()
