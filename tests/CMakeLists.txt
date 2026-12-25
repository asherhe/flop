if(NOT COMMAND catch_discover_tests AND DEFINED catch2_SOURCE_DIR)
    list(APPEND CMAKE_MODULE_PATH "${catch2_SOURCE_DIR}/extras")
endif()
include(Catch)

add_executable(flop_core_tests
    craft/actuator_tests.cpp
    craft/control_tests.cpp
    craft/craft_tests.cpp
    craft/headless_simulation_tests.cpp
    craft/ids_tests.cpp
    craft/newtonian_tests.cpp
    craft/part_plugin_tests.cpp
    craft/resources_tests.cpp
    craft/resource_registry_tests.cpp
    math/vec2_tests.cpp
    math/key_curve_tests.cpp
    math/noise_tests.cpp
    orbit/encounter_tests.cpp
    orbit/encounter_oracle_tests.cpp
    orbit/origin_tests.cpp
    orbit/patched_conics_tests.cpp
    orbit/propagation_tests.cpp
    orbit/state_tests.cpp
    physics/instant_response_tests.cpp
    world/celestial_body_tests.cpp
    world/atmospheric_motion_tests.cpp
    world/comoving_frame_tests.cpp
    world/command_router_tests.cpp
    world/craft_interaction_tests.cpp
    world/instant_collision_tests.cpp
    world/local_frame_tests.cpp
    world/surface_frame_tests.cpp
    world/surface_admission_tests.cpp
    world/terrain_tests.cpp
    world/terrain_chain_tests.cpp
    world/terrain_forecast_tests.cpp
    world/terrain_selection_tests.cpp
    world/craft_ownership_tests.cpp
    world/universe_tests.cpp
    world/universe_tick_tests.cpp
)
target_link_libraries(flop_core_tests PRIVATE flop_core Catch2::Catch2WithMain)
target_include_directories(flop_core_tests PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}")

add_executable(flop_app_tests
    "${PROJECT_SOURCE_DIR}/src/flop/render/shader/registry.cpp"
    support/orbital_scene.cpp
    app/game_scene_tests.cpp
    app/frame_tests.cpp
    app/background_framing_tests.cpp
    app/visible_terrain_tests.cpp
    app/input_routing_tests.cpp
    app/gesture_tests.cpp
    app/maneuver_planner_tests.cpp
    app/particle_tests.cpp
    app/tick_scheduler_tests.cpp
    app/trajectory_mesh_tests.cpp
    app/trajectory_path_tests.cpp
    craft/box2d_craft_tests.cpp
    config/body_decode_tests.cpp
    config/body_orbit_decode_tests.cpp
    config/body_visual_decode_tests.cpp
    config/craft_decode_tests.cpp
    config/part_decode_tests.cpp
    config/resources_decode_tests.cpp
    config/save_decode_tests.cpp
    config/shared_decode_tests.cpp
    config/config_tests.cpp
    render/shader_library_tests.cpp
)
target_link_libraries(flop_app_tests PRIVATE flop_core Catch2::Catch2WithMain)
target_include_directories(flop_app_tests PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}")
add_executable(flop_physics_benchmark EXCLUDE_FROM_ALL
    physics/warp_benchmark.cpp
    support/orbital_scene.cpp
)
target_link_libraries(flop_physics_benchmark PRIVATE flop_core box2d::box2d)
target_include_directories(flop_physics_benchmark PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}")
target_compile_definitions(flop_physics_benchmark PRIVATE
    FLOP_ENABLE_EXACT_TICK_ACCESS FLOP_ENABLE_PHYSICS_ACCESS
    FLOP_BENCHMARK_SCENARIO="${CMAKE_CURRENT_SOURCE_DIR}/fixtures/warp-v1.yaml")

target_compile_definitions(flop_core_tests PRIVATE FLOP_ENABLE_EXACT_TICK_ACCESS FLOP_ENABLE_PHYSICS_ACCESS
    FLOP_SCREENSHOT_DIR="${CMAKE_BINARY_DIR}/screenshots")
target_compile_definitions(flop_app_tests PRIVATE FLOP_ENABLE_EXACT_TICK_ACCESS FLOP_ENABLE_PHYSICS_ACCESS)

add_executable(flop_terrain_ccd_benchmark EXCLUDE_FROM_ALL physics/terrain_ccd_benchmark.cpp)
target_link_libraries(flop_terrain_ccd_benchmark PRIVATE flop_core)

add_executable(flop_surface_population_benchmark EXCLUDE_FROM_ALL physics/surface_population_benchmark.cpp)
target_link_libraries(flop_surface_population_benchmark PRIVATE flop_core)
target_include_directories(flop_surface_population_benchmark PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}")
target_compile_definitions(flop_surface_population_benchmark PRIVATE
    FLOP_ENABLE_EXACT_TICK_ACCESS FLOP_ENABLE_PHYSICS_ACCESS)

add_executable(flop_surface_sweep_benchmark EXCLUDE_FROM_ALL physics/surface_sweep_benchmark.cpp)
target_link_libraries(flop_surface_sweep_benchmark PRIVATE flop_core box2d::box2d)
target_include_directories(flop_surface_sweep_benchmark PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}")
target_compile_definitions(flop_surface_sweep_benchmark PRIVATE
    FLOP_ENABLE_EXACT_TICK_ACCESS FLOP_ENABLE_PHYSICS_ACCESS)

set(test_executables flop_core_tests flop_app_tests flop_physics_benchmark flop_terrain_ccd_benchmark flop_surface_population_benchmark flop_surface_sweep_benchmark)
if(WIN32)
    add_executable(flop_orbit_performance EXCLUDE_FROM_ALL ../tools/orbit_performance.cpp)
    target_link_libraries(flop_orbit_performance PRIVATE flop_core)
    target_compile_definitions(flop_orbit_performance PRIVATE
        FLOP_FIXTURES="${CMAKE_CURRENT_SOURCE_DIR}/fixtures")
    list(APPEND test_executables flop_orbit_performance)
endif()

flop_add_gcc_runtime(flop_test_gcc_runtime ${test_executables})
catch_discover_tests(flop_core_tests PROPERTIES LABELS core)
catch_discover_tests(flop_app_tests PROPERTIES LABELS app)

if(TARGET flop_shader_package)
    add_subdirectory(render)
endif()
