execute_process(COMMAND "${DXC}" -T ps_6_0 -E fragment
  -Fo "${OUTPUT_DIR}/dxil-reflection-fixture.dxil" "${FIXTURE_DIR}/reflection.hlsl"
  RESULT_VARIABLE result ERROR_VARIABLE error)
if(NOT result EQUAL 0)
  message(FATAL_ERROR "DXIL compilation failed: ${error}")
endif()
execute_process(COMMAND "${DXIL_REFLECT}" "${DXCOMPILER}" "${OUTPUT_DIR}/dxil-reflection-fixture.dxil"
  RESULT_VARIABLE result OUTPUT_VARIABLE output ERROR_VARIABLE error)
if(NOT result EQUAL 0)
  message(FATAL_ERROR "DXIL reflection failed: ${error}")
endif()
string(JSON stage GET "${output}" stage)
string(JSON count LENGTH "${output}" resources)
string(JSON buffer_size GET "${output}" uniform_buffers 0 size)
string(JSON member GET "${output}" uniform_buffers 0 members 0 name)
string(JSON member_type GET "${output}" uniform_buffers 0 members 0 type)
string(JSON components GET "${output}" uniform_buffers 0 members 0 components)
string(JSON offset GET "${output}" uniform_buffers 0 members 0 offset)
if(NOT stage STREQUAL "fragment" OR NOT count EQUAL 3 OR NOT buffer_size EQUAL 16 OR
   NOT member STREQUAL "tint" OR NOT member_type STREQUAL "float" OR
   NOT components EQUAL 4 OR NOT offset EQUAL 0)
  message(FATAL_ERROR "Unexpected DXIL reflection output: ${output}")
endif()
foreach(i RANGE 0 2)
  string(JSON kind GET "${output}" resources ${i} type)
  string(JSON space GET "${output}" resources ${i} space)
  string(JSON binding GET "${output}" resources ${i} binding)
  if(kind STREQUAL "uniform_buffer" AND space EQUAL 3 AND binding EQUAL 0)
    set(found_buffer TRUE)
  elseif(kind STREQUAL "sampler" AND space EQUAL 2 AND binding EQUAL 0)
    set(found_sampler TRUE)
  elseif(kind STREQUAL "texture" AND space EQUAL 2 AND binding EQUAL 0)
    set(found_texture TRUE)
  endif()
endforeach()
if(NOT found_buffer OR NOT found_sampler OR NOT found_texture)
  message(FATAL_ERROR "Unexpected DXIL resource bindings: ${output}")
endif()
if(DEFINED COMPARE AND DEFINED SPIRV_REFLECT)
  execute_process(COMMAND "${DXC}" -T ps_6_0 -E fragment -spirv -fspv-target-env=vulkan1.0
    -Fo "${OUTPUT_DIR}/dxil-comparison.spirv" "${FIXTURE_DIR}/reflection.hlsl"
    RESULT_VARIABLE result ERROR_VARIABLE error)
  if(NOT result EQUAL 0)
    message(FATAL_ERROR "SPIR-V compilation failed: ${error}")
  endif()
  execute_process(COMMAND "${SPIRV_REFLECT}" "${OUTPUT_DIR}/dxil-comparison.spirv"
    RESULT_VARIABLE result OUTPUT_VARIABLE spv ERROR_VARIABLE error)
  if(NOT result EQUAL 0)
    message(FATAL_ERROR "SPIR-V reflection failed: ${error}")
  endif()
  file(WRITE "${OUTPUT_DIR}/compare-spv.json" "${spv}")
  # Simulate trailing padding while keeping the actual reflected member layout.
  string(JSON padded SET "${output}" uniform_buffers 0 size 32)
  file(WRITE "${OUTPUT_DIR}/compare-dxil.json" "${padded}")
  execute_process(COMMAND "${CMAKE_COMMAND}" "-DSPIRV=${OUTPUT_DIR}/compare-spv.json"
    "-DDXIL=${OUTPUT_DIR}/compare-dxil.json" -P "${COMPARE}" RESULT_VARIABLE result ERROR_VARIABLE error)
  if(NOT result EQUAL 0)
    message(FATAL_ERROR "Compatible layouts rejected: ${error}")
  endif()
  if(DEFINED EMBED)
    set(records "${OUTPUT_DIR}/dxil-embed-record.txt")
    set(source "${OUTPUT_DIR}/dxil-embed-fixture.cpp")
    file(WRITE "${records}"
      "fixture|fragment|spirv|fragment|${OUTPUT_DIR}/dxil-comparison.spirv|${OUTPUT_DIR}/compare-spv.json|FALSE|${OUTPUT_DIR}/compare-dxil.json\n"
      "fixture|fragment|dxil|fragment|${OUTPUT_DIR}/dxil-reflection-fixture.dxil|${OUTPUT_DIR}/compare-spv.json|FALSE|${OUTPUT_DIR}/compare-dxil.json\n")
    execute_process(COMMAND "${CMAKE_COMMAND}" "-DINPUT=${records}" "-DOUTPUT=${source}" -P "${EMBED}"
      RESULT_VARIABLE result ERROR_VARIABLE error)
    if(NOT result EQUAL 0)
      message(FATAL_ERROR "DXIL embedding failed: ${error}")
    endif()
    file(READ "${source}" embedded)
    if(NOT embedded MATCHES "sizeof\\(bytes_1\\),1,0,0,1," OR
       NOT embedded MATCHES "[{]\"Material\", 0, 16, members_0_0[}]" OR
       NOT embedded MATCHES "[{]\"Material\", 0, 32, members_1_0[}]" OR
       NOT embedded MATCHES "members_1_0\\[\\] = [{]\n  [{]\"tint\", ScalarType::float32, 4, 0, 16[}]" OR
       NOT embedded MATCHES "textures_1\\[\\] = [{]\n  [{]\"albedo\", 0[}]" OR
       embedded MATCHES "[{]\"albedo_sampler\", 0[}]")
      message(FATAL_ERROR "DXIL counts or typed backend metadata missing from manifest")
    endif()

    string(JSON duplicated SET "${output}" resources ${count}
      "{\"name\":\"Material\",\"type\":\"uniform_buffer\",\"space\":3,\"binding\":0}")
    file(WRITE "${OUTPUT_DIR}/compare-dxil.json" "${duplicated}")
    execute_process(COMMAND "${CMAKE_COMMAND}" "-DINPUT=${records}" "-DOUTPUT=${source}" -P "${EMBED}"
      RESULT_VARIABLE result ERROR_VARIABLE error)
    if(result EQUAL 0 OR NOT error MATCHES "has 2 binding[ \r\n]+matches")
      message(FATAL_ERROR "Duplicate DXIL buffer binding was not rejected: ${error}")
    endif()
  endif()
  string(JSON bad SET "${output}" uniform_buffers 0 members 0 offset 4)
  file(WRITE "${OUTPUT_DIR}/compare-dxil.json" "${bad}")
  set(rejected_stamp "${OUTPUT_DIR}/rejected-comparison.validated")
  file(REMOVE "${rejected_stamp}")
  execute_process(COMMAND "${CMAKE_COMMAND}" "-DSPIRV=${OUTPUT_DIR}/compare-spv.json"
    "-DDXIL=${OUTPUT_DIR}/compare-dxil.json" "-DID=shader:fixture" "-DSTAGE=fragment"
    "-DOUTPUT=${rejected_stamp}" -P "${COMPARE}" RESULT_VARIABLE result ERROR_VARIABLE error)
  if(result EQUAL 0 OR EXISTS "${rejected_stamp}" OR NOT error MATCHES "offset differs"
      OR NOT error MATCHES "shader:fixture.*stage 'fragment'")
    message(FATAL_ERROR "Mismatched layouts were not rejected: ${error}")
  endif()
endif()
execute_process(COMMAND "${DXIL_REFLECT}" "${DXCOMPILER}" "${FIXTURE_DIR}/reflection.hlsl"
  RESULT_VARIABLE result ERROR_VARIABLE error)
if(result EQUAL 0 OR NOT error MATCHES "cannot reflect DXIL")
  message(FATAL_ERROR "Invalid DXIL was not rejected: ${error}")
endif()
