include(shaders)

set(smaa_header "${shader_dir}/smaa_lookup.hpp")
set(smaa_source_dir "${FLOP_BUILD_ASSETS_DIR}/resources/smaa")
set(smaa_area "${smaa_source_dir}/area.png")
set(smaa_search "${smaa_source_dir}/search.png")
set(smaa_script "${PROJECT_SOURCE_DIR}/cmake/embed_smaa.cmake")
add_custom_command(OUTPUT "${smaa_header}"
    COMMAND "${CMAKE_COMMAND}" "-DOUTPUT=${smaa_header}"
        "-DAREA_INPUT=${smaa_area}" "-DSEARCH_INPUT=${smaa_search}"
        -P "${smaa_script}"
    DEPENDS "${smaa_area}" "${smaa_search}" "${smaa_script}"
    VERBATIM)
add_custom_target(flop_smaa_lookup DEPENDS "${smaa_header}")

set(blue_noise_header "${shader_dir}/blue_noise_lookup.hpp")
set(blue_noise_texture "${FLOP_BUILD_ASSETS_DIR}/resources/blue-noise/blue_noise_128.png")
set(blue_noise_script "${PROJECT_SOURCE_DIR}/cmake/embed_blue_noise.cmake")
add_custom_command(OUTPUT "${blue_noise_header}"
    COMMAND "${CMAKE_COMMAND}" "-DOUTPUT=${blue_noise_header}"
        "-DINPUT=${blue_noise_texture}"
        -P "${blue_noise_script}"
    DEPENDS "${blue_noise_texture}" "${blue_noise_script}"
    VERBATIM)
add_custom_target(flop_blue_noise_lookup DEPENDS "${blue_noise_header}")

add_subdirectory(shaders)

add_library(flop_shader_assets INTERFACE)
target_include_directories(flop_shader_assets INTERFACE "${shader_dir}")
target_link_libraries(flop_shader_assets INTERFACE flop_shader_package)
add_dependencies(flop_shader_assets flop_smaa_lookup flop_blue_noise_lookup)
