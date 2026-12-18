cmake_minimum_required(VERSION 3.16)

find_package(yaml-cpp REQUIRED)

add_subdirectory(serial)
add_subdirectory(serial_bus)

add_library(board_io STATIC
  usbcamera/usbcamera.cpp
  cboard.cpp
  dm_imu/dm_imu.cpp
  gimbal/gimbal.cpp
)
target_link_libraries(board_io PUBLIC io serial serial_bus)
add_subdirectory(ros2)
