set(shader_scripts "${PROJECT_SOURCE_DIR}/cmake")

add_test(NAME spirv_reflection_fixtures
  COMMAND "${CMAKE_COMMAND}" "-DDXC=${dxc}" "-DSPIRV_REFLECT=$<TARGET_FILE:flop_spirv_reflect>"
    "-DOUTPUT_DIR=${CMAKE_CURRENT_BINARY_DIR}" "-DFIXTURE_DIR=${CMAKE_CURRENT_SOURCE_DIR}/fixtures"
    "-DEMBED=${shader_scripts}/embed_shaders.cmake"
    "-DTEST_DXIL=$<TARGET_EXISTS:flop_dxil_reflect>"
    -P "${CMAKE_CURRENT_SOURCE_DIR}/spirv_reflection_test.cmake")
set_tests_properties(spirv_reflection_fixtures PROPERTIES LABELS "app;shader")

if(TARGET flop_dxil_reflect)
  add_test(NAME dxil_reflection_fixture
    COMMAND "${CMAKE_COMMAND}" "-DDXC=${dxc}" "-DDXIL_REFLECT=$<TARGET_FILE:flop_dxil_reflect>"
      "-DSPIRV_REFLECT=$<TARGET_FILE:flop_spirv_reflect>"
      "-DCOMPARE=${shader_scripts}/compare_shader_reflection.cmake"
      "-DEMBED=${shader_scripts}/embed_shaders.cmake"
      "-DDXCOMPILER=${dxcompiler}"
      "-DOUTPUT_DIR=${CMAKE_CURRENT_BINARY_DIR}" "-DFIXTURE_DIR=${CMAKE_CURRENT_SOURCE_DIR}/fixtures"
      -P "${CMAKE_CURRENT_SOURCE_DIR}/dxil_reflection_test.cmake")
  set_tests_properties(dxil_reflection_fixture PROPERTIES LABELS "app;shader")
endif()

add_executable(flop_shader_package_test shader_package_test.cpp)
target_include_directories(flop_shader_package_test PRIVATE "${PROJECT_SOURCE_DIR}/src")
target_link_libraries(flop_shader_package_test PRIVATE flop_shader_package Catch2::Catch2WithMain yaml-cpp::yaml-cpp)
target_compile_definitions(flop_shader_package_test PRIVATE
  FLOP_TEST_EXPECT_DXIL=$<TARGET_EXISTS:flop_dxil_reflect>)
add_test(NAME craft_shader_package COMMAND flop_shader_package_test)
set_tests_properties(craft_shader_package PROPERTIES LABELS "app;shader")
