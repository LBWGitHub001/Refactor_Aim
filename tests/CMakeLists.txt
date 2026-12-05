if(NOT AUTO_AIM_WITH_ALGO)
  message(STATUS "tests: skipped (AUTO_AIM_WITH_ALGO=OFF)")
  return()
endif()

add_executable(standard_pipeline_test pipeline/standard_pipeline_test.cpp)
target_link_libraries(standard_pipeline_test PRIVATE mpc_debug_app)
target_compile_definitions(standard_pipeline_test PRIVATE AUTO_AIM_SOURCE_DIR="${CMAKE_SOURCE_DIR}")
add_test(NAME standard_pipeline COMMAND standard_pipeline_test)
