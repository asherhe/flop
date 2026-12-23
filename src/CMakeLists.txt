add_library(flop_core STATIC
    flop/app/game.cpp
    flop/app/game_scene.cpp
    flop/app/maneuver_planner.cpp
    flop/app/tick_scheduler.cpp
    flop/craft/craft.cpp
    flop/craft/newtonian.cpp
    flop/craft/resources.cpp
    flop/craft/resource_registry.cpp
    flop/craft/parts/part.cpp
    flop/craft/plugins/plugin_factory.cpp
    flop/craft/plugins/command.cpp
    flop/craft/plugins/engine.cpp
    flop/craft/plugins/resource.cpp
    flop/config/asset_path.cpp
    flop/config/body_catalog.cpp
    flop/config/decode/material.cpp
    flop/config/load.cpp
    flop/input/pilot_controller.cpp
    flop/orbit/origin.cpp
    flop/orbit/state.cpp
    flop/orbit/prediction/encounter.cpp
    flop/orbit/prediction/patched_conics.cpp
    flop/orbit/prediction/soi_escape.cpp
    flop/orbit/prediction/soi_intercept.cpp
    flop/orbit/propagators/universal.cpp
    flop/physics/physics_neighborhood.cpp
    flop/physics/contact_refinement.cpp
    flop/physics/instant_response.cpp
    flop/view/auto_steer.cpp
    flop/view/background_framing.cpp
    flop/view/camera.cpp
    flop/view/flight_view.cpp
    flop/view/visible_terrain.cpp
    flop/view/screen.cpp
    flop/view/input_router.cpp
    flop/view/lighting.cpp
    flop/view/maneuver_editor.cpp
    flop/view/maneuver_map.cpp
    flop/view/map_scene.cpp
    flop/view/map_sweep.cpp
    flop/view/map_viewport.cpp
    flop/view/particle_scene.cpp
    flop/world/particles.cpp
    flop/world/particle_manager.cpp
    flop/view/trajectory_mesh.cpp
    flop/view/trajectory_path.cpp
    flop/world/command_router.cpp
    flop/world/celestial_body.cpp
    flop/world/comoving_frame.cpp
    flop/world/surface_frame.cpp
    flop/world/terrain_profile.cpp
    flop/world/terrain_forecast.cpp
    flop/world/craft_interaction.cpp
    flop/world/physics_manager.cpp
    flop/world/coord_frame.cpp
    flop/world/universe.cpp
    flop/world/warp_manager.cpp
    flop/world/warp_boundaries.cpp
)
target_include_directories(flop_core PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}")
target_compile_features(flop_core PUBLIC cxx_std_20)
target_link_libraries(flop_core PUBLIC yaml-cpp::yaml-cpp PRIVATE box2d::box2d)

if(FLOP_BUILD_GAME)
    add_executable(flop
        flop/app/app.cpp
        flop/app/main.cpp
        flop/platform/input_mapper.cpp
        flop/platform/sdl_platform.cpp
        flop/render/background_pass.cpp
        flop/render/map_pass.cpp
        flop/render/material/registry.cpp
        flop/render/material/uniform.cpp
        flop/render/pipeline_cache.cpp
        flop/render/planet_pass.cpp
        flop/render/flight_atmosphere_pass.cpp
        flop/render/post_processor.cpp
        flop/render/renderer.cpp
        flop/render/shader/binding.cpp
        flop/render/shader/registry.cpp
        flop/render/texture_cache.cpp
        flop/render/ui_pass.cpp
    )

    set_target_properties(flop PROPERTIES
      RUNTIME_OUTPUT_DIRECTORY "${FLOP_DIST_DIR}"
    )

    target_link_libraries(flop PRIVATE flop_core SDL3::SDL3 flop_shader_assets)
    target_include_directories(flop SYSTEM PRIVATE "${stb_SOURCE_DIR}")

    # copy assets alongside executable
    set(FLOP_RUNTIME_ASSETS_DIR "${FLOP_ASSETS_DIR}" CACHE PATH
        "Assets to package alongside the desktop game")
    add_custom_target(flop_assets
        COMMAND "${CMAKE_COMMAND}" -E copy_directory_if_different
            "${FLOP_RUNTIME_ASSETS_DIR}"
            "$<TARGET_FILE_DIR:flop>/assets"
        COMMENT "Copying runtime assets"
        VERBATIM
    )
    add_dependencies(flop flop_assets)

    # package SDL3.dll alongside flop.exe on Windows.
    if(WIN32)
        add_custom_target(flop_sdl_runtime
            COMMAND "${CMAKE_COMMAND}" -E copy_if_different
                "$<TARGET_FILE:SDL3::SDL3-shared>"
                "$<TARGET_FILE_DIR:flop>"
            DEPENDS SDL3::SDL3-shared
            COMMENT "Copying SDL runtime DLL"
            VERBATIM
        )
        add_dependencies(flop flop_sdl_runtime)
    endif()

    flop_add_gcc_runtime(flop_gcc_runtime flop)
endif()

