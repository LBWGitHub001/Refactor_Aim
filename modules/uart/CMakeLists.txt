# serialPro：header-only 协议栈 + serialib。按帧头 id 分发回调。
# 不 add_subdirectory(serialPro)：其根 CMake 会编 example，且 serialib 要求 CMake 3.22。
find_package(Threads REQUIRED)
add_library(serialib STATIC serialPro/thirdparty/serialib/serialib.cpp)
target_include_directories(serialib PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}/serialPro/thirdparty/serialib)

add_library(serialPro INTERFACE)
target_include_directories(serialPro INTERFACE
  ${CMAKE_CURRENT_SOURCE_DIR}/serialPro/include
  ${CMAKE_CURRENT_SOURCE_DIR}/serialPro/msg_serializer)
target_link_libraries(serialPro INTERFACE serialib Threads::Threads)
