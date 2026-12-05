cmake_minimum_required(VERSION 3.16)

# serialPro：header-only 协议栈 + serialib。按帧头 id 分发回调。
# 不 add_subdirectory(serialPro)：其根 CMake 会编 example，且 serialib 要求 CMake 3.22。
find_package(Threads REQUIRED)
add_library(serialib STATIC serialPro/thirdparty/serialib/serialib.cpp)
target_include_directories(serialib PUBLIC serialPro/thirdparty/serialib)

add_library(serialPro INTERFACE)
target_include_directories(serialPro INTERFACE
  serialPro/include
  serialPro/msg_serializer
)
target_link_libraries(serialPro INTERFACE serialib Threads::Threads)

find_package(yaml-cpp REQUIRED)
add_library(serial_bus STATIC serial_bus.cpp)
target_include_directories(serial_bus PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(serial_bus PUBLIC serialPro OmniScope::Cpp yaml-cpp)
