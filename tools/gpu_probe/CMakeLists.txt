set(flop_source_dir "${PROJECT_SOURCE_DIR}/src/flop")

add_executable(flop_input_probe input_probe.cpp
    "${flop_source_dir}/platform/input_mapper.cpp"
    "${flop_source_dir}/platform/sdl_platform.cpp")
target_link_libraries(flop_input_probe PRIVATE flop_core SDL3::SDL3)
if(WIN32)
    add_custom_command(TARGET flop_input_probe POST_BUILD
        COMMAND "${CMAKE_COMMAND}" -E copy_if_different "$<TARGET_FILE:SDL3::SDL3-shared>" "$<TARGET_FILE_DIR:flop_input_probe>" VERBATIM)
endif()

flop_add_gcc_runtime(flop_probe_gcc_runtime flop_input_probe)
