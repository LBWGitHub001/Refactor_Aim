# 编译后把 Application::struct_for_view 画成结构图。
#
# 调用：auto_aim_add_struct_view(<name> <link_target> <namespace>)
# 产物：${CMAKE_BINARY_DIR}/struct/<name>.json，以及 .png/.pdf（无 Graphviz 则 .dot）。

find_package(Python3 COMPONENTS Interpreter)
find_program(AUTO_AIM_GRAPHVIZ_DOT NAMES dot)

set(_TACT_DUMP_STRUCT "${CMAKE_SOURCE_DIR}/library/TacT/tact/tools/dump_struct.cpp")
set(_TACT_VIEW_STRUCT_PY "${CMAKE_SOURCE_DIR}/library/TacT/tact/tools/view_struct.py")

if(AUTO_AIM_VIEW_STRUCT)
  if(NOT Python3_Interpreter_FOUND)
    message(WARNING "AUTO_AIM_VIEW_STRUCT 需要 Python3，已跳过结构图")
  else()
    if(NOT TARGET auto_aim_struct_view)
      add_custom_target(
        auto_aim_struct_view ALL
        COMMENT "结构图在 ${CMAKE_BINARY_DIR}/struct")
    endif()
    if(AUTO_AIM_GRAPHVIZ_DOT)
      message(STATUS "结构图格式: png、pdf（找到 ${AUTO_AIM_GRAPHVIZ_DOT}）")
    else()
      message(STATUS "未找到 Graphviz dot，结构图只写 DOT")
    endif()
  endif()
endif()

function(auto_aim_add_struct_view name link_target ns)
  if(NOT AUTO_AIM_VIEW_STRUCT)
    return()
  endif()
  if(NOT Python3_Interpreter_FOUND)
    return()
  endif()
  if(NOT TARGET auto_aim_struct_view)
    return()
  endif()
  if(NOT EXISTS "${_TACT_DUMP_STRUCT}")
    message(WARNING "找不到 TacT dump_struct.cpp，已跳过结构图")
    return()
  endif()

  set(_dump "${name}_dump_struct")
  add_executable(${_dump} EXCLUDE_FROM_ALL "${_TACT_DUMP_STRUCT}")
  target_link_libraries(${_dump} PRIVATE ${link_target})
  target_compile_definitions(${_dump} PRIVATE TACT_DUMP_NS=${ns})
  set_property(
    TARGET ${_dump}
    APPEND
    PROPERTY LINK_DEPENDS "${_TACT_VIEW_STRUCT_PY}")

  set(_struct_dir "${CMAKE_BINARY_DIR}/struct")
  set(_json "${_struct_dir}/${name}.json")
  if(AUTO_AIM_GRAPHVIZ_DOT)
    set(_png "${_struct_dir}/${name}.png")
    set(_pdf "${_struct_dir}/${name}.pdf")
    add_custom_command(
      TARGET ${_dump}
      POST_BUILD
      COMMAND "${CMAKE_COMMAND}" -E make_directory "${_struct_dir}"
      COMMAND "$<TARGET_FILE:${_dump}>" "${_json}"
      COMMAND
        "${Python3_EXECUTABLE}"
        "${_TACT_VIEW_STRUCT_PY}"
        "${_json}"
        --format png
        -o "${_png}"
      COMMAND
        "${Python3_EXECUTABLE}"
        "${_TACT_VIEW_STRUCT_PY}"
        "${_json}"
        --format pdf
        -o "${_pdf}"
      COMMENT "写出 ${name} 结构图（png、pdf）"
      VERBATIM)
  else()
    set(_dot "${_struct_dir}/${name}.dot")
    add_custom_command(
      TARGET ${_dump}
      POST_BUILD
      COMMAND "${CMAKE_COMMAND}" -E make_directory "${_struct_dir}"
      COMMAND "$<TARGET_FILE:${_dump}>" "${_json}"
      COMMAND
        "${Python3_EXECUTABLE}"
        "${_TACT_VIEW_STRUCT_PY}"
        "${_json}"
        --format dot
        -o "${_dot}"
      COMMENT "写出 ${name} 结构图（dot）"
      VERBATIM)
  endif()

  add_dependencies(auto_aim_struct_view ${_dump})
  if(TARGET ${name})
    add_dependencies(${name} ${_dump})
  endif()
endfunction()
