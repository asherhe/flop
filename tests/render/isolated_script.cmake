cmake_minimum_required(VERSION 3.26)

# Serialize allocation only. Each child can fail fatally without bypassing cleanup.
file(LOCK "${CMAKE_CURRENT_BINARY_DIR}/scratch.lock" TIMEOUT 30)
string(RANDOM LENGTH 20 nonce)
set(scratch "${CMAKE_CURRENT_BINARY_DIR}/reflection-${nonce}")
if(EXISTS "${scratch}")
  message(FATAL_ERROR "Scratch directory already exists: ${scratch}")
endif()
file(MAKE_DIRECTORY "${scratch}")
file(LOCK "${CMAKE_CURRENT_BINARY_DIR}/scratch.lock" RELEASE)

# Forward arguments after cmake -P isolated_script.cmake --.
math(EXPR last "${CMAKE_ARGC} - 1")
foreach(index RANGE 4 ${last})
  list(APPEND args "${CMAKE_ARGV${index}}")
endforeach()
execute_process(COMMAND "${CMAKE_COMMAND}" "-DOUTPUT_DIR=${scratch}" ${args}
  WORKING_DIRECTORY "${scratch}" RESULT_VARIABLE result)
file(REMOVE_RECURSE "${scratch}")
if(EXISTS "${scratch}")
  message(FATAL_ERROR "Cannot remove ${scratch}")
endif()
if(NOT result STREQUAL "0")
  message(FATAL_ERROR "Reflection job failed: ${result}")
endif()
