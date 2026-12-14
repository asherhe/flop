# Ninja may reuse a configured compiler from a shell without MinGW on PATH.
# GCC locates cc1plus itself, but Windows must also find its math and runtime
# DLLs when compiling the tests and their dependencies.
if(BUILD_TESTING AND MINGW AND CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
    foreach(lang IN ITEMS C CXX)
        get_filename_component(compiler_bin "${CMAKE_${lang}_COMPILER}" DIRECTORY)
        foreach(step IN ITEMS COMPILER LINKER)
            list(PREPEND CMAKE_${lang}_${step}_LAUNCHER
                "${CMAKE_COMMAND}" -E env --modify "PATH=path_list_prepend:${compiler_bin}" --)
        endforeach()
    endforeach()
endif()

function(flop_add_gcc_runtime runtime_target executable)
    if(NOT MINGW OR NOT CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
        return()
    endif()

    get_filename_component(compiler_dir "${CMAKE_CXX_COMPILER}" DIRECTORY)
    set(runtime_dlls)
    foreach(dll IN ITEMS libgcc_s_seh-1.dll libstdc++-6.dll libwinpthread-1.dll)
        set(dll_path "dll_path-NOTFOUND")
        find_file(dll_path NAMES "${dll}"
            HINTS "${compiler_dir}" ${CMAKE_CXX_IMPLICIT_LINK_DIRECTORIES}
            NO_DEFAULT_PATH NO_CACHE
        )
        if(NOT dll_path)
            message(FATAL_ERROR "Could not locate MinGW runtime ${dll} near ${CMAKE_CXX_COMPILER}")
        endif()
        list(APPEND runtime_dlls "${dll_path}")
    endforeach()

    add_custom_target("${runtime_target}"
        COMMAND "${CMAKE_COMMAND}" -E make_directory "$<TARGET_FILE_DIR:${executable}>"
        COMMAND "${CMAKE_COMMAND}" -E copy_if_different
            ${runtime_dlls} "$<TARGET_FILE_DIR:${executable}>"
        COMMENT "Copying MinGW runtime DLLs"
        VERBATIM
    )

    # additional executables share this output directory
    foreach(target IN ITEMS "${executable}" ${ARGN})
        add_dependencies("${target}" "${runtime_target}")
    endforeach()
endfunction()
