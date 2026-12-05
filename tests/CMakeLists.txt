add_executable(standard_pipeline_test pipeline/standard_pipeline_test.cpp)
target_link_libraries(standard_pipeline_test PRIVATE auto_aim::modules)
target_compile_definitions(standard_pipeline_test PRIVATE AUTO_AIM_SOURCE_DIR="${CMAKE_SOURCE_DIR}")
add_test(NAME standard_pipeline COMMAND standard_pipeline_test)

add_executable(mt_fanout_test pipeline/mt_fanout_test.cpp)
target_link_libraries(mt_fanout_test PRIVATE auto_aim::modules)
target_compile_definitions(mt_fanout_test PRIVATE AUTO_AIM_SOURCE_DIR="${CMAKE_SOURCE_DIR}")
add_test(NAME mt_fanout COMMAND mt_fanout_test)

if(AUTO_AIM_WITH_IO AND AUTO_AIM_WITH_INFER AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/legacy/CMakeLists.txt")
  add_subdirectory(legacy)
endif()
