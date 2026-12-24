file(READ "${INPUT}" bytes HEX)
string(REGEX REPLACE "(..)" "0x\\1," bytes "${bytes}")

get_filename_component(output_dir "${OUTPUT}" DIRECTORY)
file(MAKE_DIRECTORY "${output_dir}")
file(WRITE "${OUTPUT}" "#pragma once\nnamespace flop::render::blue_noise {\n")
file(APPEND "${OUTPUT}" "inline constexpr unsigned char texture[] = {${bytes}};\n")
file(APPEND "${OUTPUT}" "}\n")
