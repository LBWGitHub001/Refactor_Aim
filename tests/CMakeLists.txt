if(NOT AUTO_AIM_WITH_ALGO)
  message(STATUS "tests: skipped (AUTO_AIM_WITH_ALGO=OFF)")
  return()
endif()

add_executable(standard_pipeline_test pipeline/standard_pipeline_test.cpp)
target_link_libraries(standard_pipeline_test PRIVATE mpc_debug_app)
target_compile_definitions(standard_pipeline_test PRIVATE AUTO_AIM_SOURCE_DIR="${CMAKE_SOURCE_DIR}")
add_test(NAME standard_pipeline COMMAND standard_pipeline_test)

if(TARGET frame_support)
  add_executable(frame_pipeline_test pipeline/frame_pipeline_test.cpp)
  target_link_libraries(frame_pipeline_test PRIVATE frame_support)
  target_compile_definitions(frame_pipeline_test PRIVATE AUTO_AIM_SOURCE_DIR="${CMAKE_SOURCE_DIR}")
  add_test(NAME frame_pipeline COMMAND frame_pipeline_test)
endif()

foreach(app IN ITEMS mpc_debug auto_aim_debug_mpc waggle mt_auto_aim_debug
                     auto_buff_debug_mpc sentry_multithread)
  if(TARGET ${app}_dump_struct)
    add_test(NAME struct_view_${app}
      COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/pipeline/struct_view_test.py"
              "${CMAKE_BINARY_DIR}/struct/${app}.json")
  endif()
endforeach()
