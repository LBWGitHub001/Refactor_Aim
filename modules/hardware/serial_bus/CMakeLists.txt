add_library(serial_bus STATIC serial_bus.cpp)
target_include_directories(serial_bus PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(serial_bus PUBLIC serialPro tools)
