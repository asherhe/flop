# Ninja may reuse a configured compiler from a shell without MinGW on PATH.
# Each compile and link command inherits the runtime DLL directory of its driver.
if(CMAKE_HOST_WIN32 AND MINGW)
    foreach(lang IN ITEMS C CXX)
        if(NOT CMAKE_${lang}_COMPILER_ID STREQUAL "GNU")
            continue()
        endif()
        list(GET CMAKE_${lang}_COMPILER 0 compiler)
        get_filename_component(compiler_bin "${compiler}" DIRECTORY)
        foreach(step IN ITEMS COMPILER LINKER)
            list(PREPEND CMAKE_${lang}_${step}_LAUNCHER
                "${CMAKE_COMMAND}" -E env --modify "PATH=path_list_prepend:${compiler_bin}" --)
        endforeach()

        # Ninja's GNU dependency scan and windres rules bypass the launchers.
        if(lang STREQUAL "CXX")
            set(driver_rule CMAKE_CXX_SCANDEP_SOURCE)
        else()
            set(driver_rule CMAKE_RC_COMPILE_OBJECT)
        endif()
        if(${driver_rule})
            string(PREPEND ${driver_rule}
                "\"${CMAKE_COMMAND}\" -E env --modify \"PATH=path_list_prepend:${compiler_bin}\" -- ")
        endif()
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
