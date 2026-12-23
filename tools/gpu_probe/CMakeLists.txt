set(flop_source_dir "${PROJECT_SOURCE_DIR}/src/flop")

add_executable(flop_input_probe input_probe.cpp
    "${flop_source_dir}/platform/input_mapper.cpp"
    "${flop_source_dir}/platform/sdl_platform.cpp")
target_link_libraries(flop_input_probe PRIVATE flop_core SDL3::SDL3)
if(WIN32)
    add_custom_command(TARGET flop_input_probe POST_BUILD
        COMMAND "${CMAKE_COMMAND}" -E copy_if_different "$<TARGET_FILE:SDL3::SDL3-shared>" "$<TARGET_FILE_DIR:flop_input_probe>" VERBATIM)
endif()

set(flop_gpu_renderer_sources
    "${flop_source_dir}/render/background_pass.cpp"
    "${flop_source_dir}/render/map_pass.cpp"
    "${flop_source_dir}/render/planet_pass.cpp"
    "${flop_source_dir}/render/flight_atmosphere_pass.cpp"
    "${flop_source_dir}/render/material/registry.cpp"
    "${flop_source_dir}/render/material/uniform.cpp"
    "${flop_source_dir}/render/pipeline_cache.cpp"
    "${flop_source_dir}/render/post_processor.cpp"
    "${flop_source_dir}/render/renderer.cpp"
    "${flop_source_dir}/render/shader/binding.cpp"
    "${flop_source_dir}/render/shader/registry.cpp"
    "${flop_source_dir}/render/texture_cache.cpp"
    "${flop_source_dir}/render/ui_pass.cpp")
add_executable(flop_renderer_probe renderer_probe.cpp ${flop_gpu_renderer_sources})
target_link_libraries(flop_renderer_probe PRIVATE flop_core SDL3::SDL3 flop_shader_assets)
target_include_directories(flop_renderer_probe SYSTEM PRIVATE "${stb_SOURCE_DIR}")
target_compile_definitions(flop_renderer_probe PRIVATE FLOP_RENDER_TESTING)
if(WIN32)
    add_custom_command(TARGET flop_renderer_probe POST_BUILD
        COMMAND "${CMAKE_COMMAND}" -E copy_if_different "$<TARGET_FILE:SDL3::SDL3-shared>" "$<TARGET_FILE_DIR:flop_renderer_probe>" VERBATIM)
endif()

add_executable(flop_scene_lighting_probe scene_lighting_probe.cpp ${flop_gpu_renderer_sources})
target_link_libraries(flop_scene_lighting_probe PRIVATE flop_core SDL3::SDL3 flop_shader_assets)
target_include_directories(flop_scene_lighting_probe SYSTEM PRIVATE "${stb_SOURCE_DIR}")
target_compile_definitions(flop_scene_lighting_probe PRIVATE FLOP_RENDER_TESTING)
if(WIN32)
    add_custom_command(TARGET flop_scene_lighting_probe POST_BUILD
        COMMAND "${CMAKE_COMMAND}" -E copy_if_different "$<TARGET_FILE:SDL3::SDL3-shared>" "$<TARGET_FILE_DIR:flop_scene_lighting_probe>" VERBATIM)
endif()

add_executable(flop_orbit_lighting_capture orbit_lighting_capture.cpp ${flop_gpu_renderer_sources})
target_link_libraries(flop_orbit_lighting_capture PRIVATE flop_core SDL3::SDL3 flop_shader_assets)
target_include_directories(flop_orbit_lighting_capture SYSTEM PRIVATE "${stb_SOURCE_DIR}")
target_compile_definitions(flop_orbit_lighting_capture PRIVATE FLOP_RENDER_TESTING)
if(WIN32)
    add_custom_command(TARGET flop_orbit_lighting_capture POST_BUILD
        COMMAND "${CMAKE_COMMAND}" -E copy_if_different "$<TARGET_FILE:SDL3::SDL3-shared>" "$<TARGET_FILE_DIR:flop_orbit_lighting_capture>" VERBATIM)
endif()

flop_add_gcc_runtime(flop_probe_gcc_runtime
    flop_input_probe flop_renderer_probe flop_scene_lighting_probe flop_orbit_lighting_capture)
