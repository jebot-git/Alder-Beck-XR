cmake_minimum_required(VERSION 3.20)
project(AlderBeckWindows LANGUAGES C CXX)

if(NOT MINGW OR NOT CMAKE_SIZEOF_VOID_P EQUAL 8)
    message(FATAL_ERROR "Configure with packaging/windows/toolchain.cmake (x86_64 LLVM-MinGW)")
endif()

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

get_filename_component(root "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)
get_filename_component(parent "${root}/.." ABSOLUTE)

# Locate XR64 (xr-engine) source checkout.
set(_default_engine "${root}/engine")
if(NOT EXISTS "${_default_engine}/include/xr64.hpp")
    foreach(_cand "${parent}/de-xr/xr-engine" "${parent}/xr-engine" "/home/blux/de-xr/xr-engine")
        if(EXISTS "${_cand}/include/xr64.hpp")
            set(_default_engine "${_cand}")
            break()
        endif()
    endforeach()
endif()
set(XR64_SOURCE_DIR "${_default_engine}" CACHE PATH "XR64 engine source checkout")
if(NOT EXISTS "${XR64_SOURCE_DIR}/include/xr64.hpp")
    message(FATAL_ERROR "Set XR64_SOURCE_DIR to an xr-engine checkout")
endif()

# Locate prebuilt x86_64 Windows dependencies (SDL2, OpenXR loader, Opus, GLEW) and headers/licenses.
set(_default_mecha_win "")
foreach(_cand
    "${parent}/de-xr/Mecha-Hack-XR/build-mecha-windows"
    "${parent}/Mecha-Hack-XR/build-mecha-windows"
    "/home/blux/de-xr/Mecha-Hack-XR/build-mecha-windows")
    if(EXISTS "${_cand}/deps/sdl2/SDL2.dll")
        set(_default_mecha_win "${_cand}")
        break()
    endif()
endforeach()
set(MECHA_WINDOWS_BUILD "${_default_mecha_win}" CACHE PATH "Prebuilt Windows x86_64 Release dependency build")

set(_default_iron_deps "")
foreach(_cand
    "${parent}/de-xr/Iron-Soldier-XR/.deps/src"
    "${parent}/Iron-Soldier-XR/.deps/src"
    "/home/blux/de-xr/Iron-Soldier-XR/.deps/src")
    if(EXISTS "${_cand}/openxr/include/openxr/openxr.h")
        set(_default_iron_deps "${_cand}")
        break()
    endif()
endforeach()
set(IRON_DEPS "${_default_iron_deps}" CACHE PATH "Portable Windows dependency sources/headers")

if(NOT MECHA_WINDOWS_BUILD OR NOT EXISTS "${MECHA_WINDOWS_BUILD}/deps/sdl2/SDL2.dll")
    message(FATAL_ERROR "Prebuilt Windows dependencies not found. Set MECHA_WINDOWS_BUILD.")
endif()
if(NOT IRON_DEPS OR NOT EXISTS "${IRON_DEPS}/openxr/include/openxr/openxr.h")
    message(FATAL_ERROR "Portable dependency headers/licenses not found. Set IRON_DEPS.")
endif()

set(b "${MECHA_WINDOWS_BUILD}")
set(d "${IRON_DEPS}")

# Apply Alder Beck's XR64 hand-input patch to build-local copies so upstream xr-engine stays clean.
find_program(PATCH_EXECUTABLE patch REQUIRED)
set(overlay "${CMAKE_CURRENT_BINARY_DIR}/xr-hands")
file(MAKE_DIRECTORY "${overlay}")
set(patchfile "${root}/cmake/xr64-hands.patch")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${patchfile}")
foreach(_src src/xr.cpp src/xr_hand_input.cpp include/xr.hpp include/xr_hand_input.hpp)
    get_filename_component(_name "${_src}" NAME)
    configure_file("${XR64_SOURCE_DIR}/${_src}" "${overlay}/${_name}" COPYONLY)
endforeach()
execute_process(
    COMMAND "${PATCH_EXECUTABLE}" --batch --fuzz=0 -p1 -i "${patchfile}"
    WORKING_DIRECTORY "${overlay}"
    COMMAND_ERROR_IS_FATAL ANY)

# Common Windows include paths & compile definitions for XR64 + Alder Beck.
set(_win_includes
    "${XR64_SOURCE_DIR}/include"
    "${d}/opus/include"
    "${d}/json/include"
    "${d}/openxr/include"
    "${d}/glew/include"
    "${b}/deps/sdl2/include/SDL2"
    "${b}/deps/sdl2/include-config-release/SDL2")
set(_win_defs NOMINMAX WIN32_LEAN_AND_MEAN GLEW_STATIC)

# XR64 engine static libraries for Windows OpenXR (WGL + XrGraphicsBindingOpenGLWin32KHR).
add_library(xrengine STATIC
    "${XR64_SOURCE_DIR}/src/collision.cpp"
    "${XR64_SOURCE_DIR}/src/md3.cpp")
target_include_directories(xrengine PUBLIC "${XR64_SOURCE_DIR}/include")
target_compile_definitions(xrengine PUBLIC ${_win_defs})
target_compile_options(xrengine PRIVATE -Wall -Wextra -Wpedantic)

add_library(xrengine-gl STATIC
    "${XR64_SOURCE_DIR}/src/mesh_renderer.cpp")
target_include_directories(xrengine-gl PUBLIC ${_win_includes})
target_link_libraries(xrengine-gl PUBLIC xrengine)
target_compile_options(xrengine-gl PRIVATE -Wall -Wextra -Wpedantic)

add_library(xrengine-audio STATIC
    "${XR64_SOURCE_DIR}/src/mop.cpp"
    "${XR64_SOURCE_DIR}/src/speech.cpp"
    "${XR64_SOURCE_DIR}/src/wav.cpp")
target_include_directories(xrengine-audio PUBLIC ${_win_includes})
target_compile_definitions(xrengine-audio PUBLIC ${_win_defs})
target_compile_options(xrengine-audio PRIVATE -Wall -Wextra -Wpedantic)

add_library(xrengine-openxr STATIC
    "${overlay}/xr.cpp"
    "${overlay}/xr_hand_input.cpp")
target_compile_definitions(xrengine-openxr PRIVATE TEMPEST_OPENXR=1 PUBLIC ${_win_defs})
target_include_directories(xrengine-openxr BEFORE PUBLIC "${overlay}")
target_include_directories(xrengine-openxr PUBLIC ${_win_includes})
target_compile_options(xrengine-openxr PRIVATE -Wall -Wextra -Wpedantic)

# Alder Beck Windows OpenXR executable (console subsystem so --test / --probe-xr work cleanly too).
add_executable(vhunt
    "${root}/src/main.cpp"
    "${root}/src/headset.cpp"
    "${root}/src/weather.cpp"
    "${root}/src/atmosphere.cpp"
    "${root}/src/equipment.cpp"
    "${root}/src/firearms.cpp"
    "${root}/src/anatomy.cpp"
    "${root}/src/simulation.cpp"
    "${root}/src/sim_test.cpp"
    "${root}/src/save_game.cpp"
    "${root}/src/art.cpp"
    "${root}/src/weapon_art.cpp"
    "${root}/src/vr_menu.cpp"
    "${root}/src/wardrobe.cpp"
    "${root}/src/lodge.cpp"
    "${root}/src/field_map.cpp"
    "${root}/src/binoculars.cpp"
    "${root}/src/hunting_lure.cpp"
    "${root}/src/gloves.cpp"
    "${root}/src/sound.cpp"
    "${root}/src/effects.cpp"
    "${root}/habitat/habitat.cpp")
target_compile_features(vhunt PRIVATE cxx_std_20)
target_compile_definitions(vhunt PRIVATE ${_win_defs} VH_ASSETS="assets")
target_include_directories(vhunt PRIVATE "${overlay}" "${root}" ${_win_includes})
target_compile_options(vhunt PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(vhunt PRIVATE
    xrengine-openxr
    xrengine-gl
    xrengine-audio
    xrengine
    "${b}/deps/opus/libopus.a"
    "${b}/deps/sdl2/libSDL2main.a"
    "${b}/deps/sdl2/libSDL2.dll.a"
    "${b}/deps/openxr/src/loader/libopenxr_loader.dll.a"
    "${b}/libiron-glew.a"
    opengl32 winmm imm32 version setupapi shell32 ole32 oleaut32 advapi32 cfgmgr32 user32 gdi32 uuid)

# Locate LLVM-MinGW runtime DLLs alongside the active toolchain.
if(DEFINED LLVM_MINGW_DIR AND EXISTS "${LLVM_MINGW_DIR}/x86_64-w64-mingw32/bin/libc++.dll")
    set(_mingw_runtime_bin "${LLVM_MINGW_DIR}/x86_64-w64-mingw32/bin")
else()
    set(_mingw_runtime_bin "${d}/llvm-mingw/x86_64-w64-mingw32/bin")
endif()

install(TARGETS vhunt RUNTIME DESTINATION .)
install(FILES
    "${b}/deps/sdl2/SDL2.dll"
    "${b}/deps/openxr/src/loader/libopenxr_loader.dll"
    "${_mingw_runtime_bin}/libc++.dll"
    "${_mingw_runtime_bin}/libunwind.dll"
    DESTINATION .)

install(FILES "${d}/sdl2/LICENSE.txt" DESTINATION licenses RENAME SDL2.txt)
install(FILES "${d}/openxr/LICENSE" DESTINATION licenses RENAME OpenXR.txt)
install(FILES "${d}/glew/LICENSE.txt" DESTINATION licenses RENAME GLEW.txt)
install(FILES "${d}/llvm-mingw/LICENSE.TXT" DESTINATION licenses RENAME LLVM-MinGW.txt)
install(FILES "${d}/opus/COPYING" DESTINATION licenses RENAME Opus.txt)
install(FILES "${d}/json/LICENSE.MIT" DESTINATION licenses RENAME nlohmann-json.txt)
