foreach(fixture IN ITEMS reflection reflection_invalid reflection_separate)
  execute_process(COMMAND "${DXC}" -T ps_6_0 -E fragment -spirv -fspv-target-env=vulkan1.0
    -Fo "${OUTPUT_DIR}/${fixture}.spirv" "${FIXTURE_DIR}/${fixture}.hlsl"
    RESULT_VARIABLE result ERROR_VARIABLE error)
  if(NOT result EQUAL 0)
    message(FATAL_ERROR "Fixture compilation failed: ${error}")
  endif()
  execute_process(COMMAND "${SPIRV_REFLECT}" "${OUTPUT_DIR}/${fixture}.spirv"
    RESULT_VARIABLE result OUTPUT_VARIABLE json ERROR_VARIABLE error)
  if(fixture STREQUAL reflection)
    if(NOT result EQUAL 0)
      message(FATAL_ERROR "Reflection failed: ${error}")
    endif()
    string(JSON stage GET "${json}" stage)
    string(JSON member GET "${json}" uniform_buffers 0 members 0 name)
    string(JSON offset GET "${json}" uniform_buffers 0 members 0 offset)
    string(JSON texture GET "${json}" textures 0 name)
    if(NOT stage STREQUAL "fragment" OR NOT member STREQUAL "tint" OR
       NOT offset EQUAL 0 OR NOT texture STREQUAL "albedo")
      message(FATAL_ERROR "Unexpected reflection: ${json}")
    endif()
    if(DEFINED EMBED)
      set(metadata "${OUTPUT_DIR}/reflection-fixture.spirv.reflection.json")
      set(records "${OUTPUT_DIR}/reflection-fixture-manifest.txt")
      set(source "${OUTPUT_DIR}/reflection-fixture.cpp")
      file(WRITE "${metadata}" "${json}")
      file(WRITE "${records}" "fixture|fragment|spirv|fragment|${OUTPUT_DIR}/reflection.spirv|${metadata}|FALSE|none\n")
      execute_process(COMMAND "${CMAKE_COMMAND}" "-DINPUT=${records}" "-DOUTPUT=${source}" -P "${EMBED}"
        RESULT_VARIABLE embed_result ERROR_VARIABLE embed_error)
      if(NOT embed_result EQUAL 0)
        message(FATAL_ERROR "SPIR-V embedding failed: ${embed_error}")
      endif()
      file(READ "${source}" embedded)
      if(NOT embedded MATCHES "sizeof\\(bytes_0\\),1,0,0,1," OR
         NOT embedded MATCHES "[{]\"albedo\", 0[}]" OR
         NOT embedded MATCHES "[{]\"Material\", 0, 16, members_0_0[}]" OR
         NOT embedded MATCHES "[{]\"tint\", ScalarType::float32, 4, 0, 16[}]" OR
         embedded MATCHES "\"uniform_buffers\"")
        message(FATAL_ERROR "Unexpected reflection metadata in the SPIR-V manifest")
      endif()
      file(WRITE "${records}" "fixture|fragment|dxil|fragment|${OUTPUT_DIR}/reflection.spirv|${metadata}|FALSE|none\n")
      execute_process(COMMAND "${CMAKE_COMMAND}" "-DINPUT=${records}" "-DOUTPUT=${source}" -P "${EMBED}"
        RESULT_VARIABLE embed_result ERROR_VARIABLE embed_error)
      if(embed_result EQUAL 0 OR NOT embed_error MATCHES "independent reflection")
        message(FATAL_ERROR "Unverified DXIL was not rejected: ${embed_error}")
      endif()

      # Exercise the resource-free manifest path with synthetic reflection.
      file(WRITE "${metadata}" "{\"stage\":\"fragment\",\"entrypoint\":\"fragment\",\"uniform_buffers\":[],\"textures\":[]}\n")
      file(WRITE "${records}" "fixture|fragment|dxil|fragment|${OUTPUT_DIR}/reflection.spirv|${metadata}|TRUE|none\n")
      execute_process(COMMAND "${CMAKE_COMMAND}" "-DINPUT=${records}" "-DOUTPUT=${source}" -P "${EMBED}"
        RESULT_VARIABLE embed_result ERROR_VARIABLE embed_error)
      if(NOT embed_result EQUAL 0)
        message(FATAL_ERROR "Resource-free DXIL embedding failed: ${embed_error}")
      endif()
      file(READ "${source}" embedded)
      if(NOT embedded MATCHES "sizeof\\(bytes_0\\),0,0,0,0,[{][{][}],[{][}][}]" OR
         embedded MATCHES "constexpr Reflected")
        message(FATAL_ERROR "Resource-free stage did not have empty reflection")
      endif()
    endif()
  elseif(fixture STREQUAL reflection_invalid AND (result EQUAL 0 OR NOT error MATCHES "consecutive"))
    message(FATAL_ERROR "Invalid binding accepted or wrong diagnostic: ${error}")
  elseif(fixture STREQUAL reflection_separate AND (result EQUAL 0 OR NOT error MATCHES "separate textures"))
    message(FATAL_ERROR "Separate texture accepted or wrong diagnostic: ${error}")
  endif()
endforeach()

# the Vulkan attribute must also compile for the Direct3D variant when packaged.
if(TEST_DXIL)
execute_process(COMMAND "${DXC}" -T ps_6_0 -E fragment
  -Fo "${OUTPUT_DIR}/reflection.dxil" "${FIXTURE_DIR}/reflection.hlsl"
  RESULT_VARIABLE result ERROR_VARIABLE error)
if(NOT result EQUAL 0)
  message(FATAL_ERROR "DXIL fixture compilation failed: ${error}")
endif()

endif()
