# CMake toolchain file for cross-compiling Alder Beck to Windows x86_64 with LLVM-MinGW.
set(CMAKE_SYSTEM_NAME Windows)
set(CMAKE_SYSTEM_PROCESSOR x86_64)

if(NOT LLVM_MINGW_DIR AND DEFINED ENV{LLVM_MINGW_DIR})
    set(LLVM_MINGW_DIR "$ENV{LLVM_MINGW_DIR}")
endif()

if(NOT LLVM_MINGW_DIR)
    get_filename_component(_vhunt_root "${CMAKE_CURRENT_LIST_DIR}/../.." ABSOLUTE)
    get_filename_component(_vhunt_parent "${_vhunt_root}/.." ABSOLUTE)
    foreach(_cand
        "${_vhunt_parent}/de-xr/Iron-Soldier-XR/.deps/src/llvm-mingw"
        "${_vhunt_parent}/Iron-Soldier-XR/.deps/src/llvm-mingw"
        "/home/blux/de-xr/Iron-Soldier-XR/.deps/src/llvm-mingw")
        if(EXISTS "${_cand}/bin/x86_64-w64-mingw32-clang++")
            set(LLVM_MINGW_DIR "${_cand}")
            break()
        endif()
    endforeach()
endif()

if(NOT LLVM_MINGW_DIR OR NOT EXISTS "${LLVM_MINGW_DIR}/bin/x86_64-w64-mingw32-clang++")
    message(FATAL_ERROR "LLVM-MinGW x86_64 toolchain not found. Set LLVM_MINGW_DIR to your llvm-mingw root.")
endif()

set(LLVM_MINGW_DIR "${LLVM_MINGW_DIR}" CACHE PATH "LLVM-MinGW toolchain root" FORCE)
set(_tc_bin "${LLVM_MINGW_DIR}/bin")
set(_tc_triple "x86_64-w64-mingw32")

set(CMAKE_C_COMPILER "${_tc_bin}/${_tc_triple}-clang")
set(CMAKE_CXX_COMPILER "${_tc_bin}/${_tc_triple}-clang++")
set(CMAKE_RC_COMPILER "${_tc_bin}/${_tc_triple}-windres")
set(CMAKE_AR "${_tc_bin}/${_tc_triple}-ar" CACHE FILEPATH "" FORCE)
set(CMAKE_RANLIB "${_tc_bin}/${_tc_triple}-ranlib" CACHE FILEPATH "" FORCE)
set(CMAKE_STRIP "${_tc_bin}/${_tc_triple}-strip" CACHE FILEPATH "" FORCE)

set(CMAKE_FIND_ROOT_PATH "${LLVM_MINGW_DIR}/${_tc_triple}")
set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_PACKAGE ONLY)
