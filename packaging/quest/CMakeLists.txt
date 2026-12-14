cmake_minimum_required(VERSION 3.22)
project(AlderBeckQuest LANGUAGES C CXX)

if(NOT ANDROID OR NOT ANDROID_ABI STREQUAL "arm64-v8a")
  message(FATAL_ERROR "Use the Android NDK arm64-v8a toolchain")
endif()

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

get_filename_component(ROOT "${CMAKE_CURRENT_LIST_DIR}/../.." ABSOLUTE)

set(default_engine "${ROOT}/engine")
if(NOT EXISTS "${default_engine}/include/xr64.hpp")
  set(default_engine "${ROOT}/../de-xr/xr-engine")
endif()
set(XR64_SOURCE_DIR "${default_engine}" CACHE PATH "XR64 engine source checkout")
if(NOT EXISTS "${XR64_SOURCE_DIR}/include/xr64.hpp")
  message(FATAL_ERROR "Set XR64_SOURCE_DIR to an xr-engine checkout")
endif()

set(MECHA_QUEST_BUILD_DIR "${ROOT}/../de-xr/Mecha-Hack-XR/build-mecha-quest" CACHE PATH "Prebuilt Quest arm64 SDL2 directory")
set(IRON_DEPS "${ROOT}/../de-xr/Iron-Soldier-XR/.deps/src" CACHE PATH "Portable Quest dependency cache (OpenXR Android, nlohmann/json)")

add_library(SDL2::SDL2 SHARED IMPORTED)
set_target_properties(SDL2::SDL2 PROPERTIES
  IMPORTED_LOCATION "${MECHA_QUEST_BUILD_DIR}/deps/sdl2/libSDL2.so"
  INTERFACE_INCLUDE_DIRECTORIES "${MECHA_QUEST_BUILD_DIR}/deps/sdl2/include-config-release/SDL2;${MECHA_QUEST_BUILD_DIR}/deps/sdl2/include/SDL2")

add_library(quest_openxr SHARED IMPORTED)
set_target_properties(quest_openxr PROPERTIES
  IMPORTED_LOCATION "${IRON_DEPS}/openxr-android/jni/arm64-v8a/libopenxr_loader.so"
  INTERFACE_INCLUDE_DIRECTORIES "${IRON_DEPS}/openxr-android/prefab/modules/headers/include")

# Apply Alder Beck's dual-hand haptic & hand-input overlay patch to build-local XR64 copies.
find_program(PATCH_EXECUTABLE patch REQUIRED)
set(overlay "${CMAKE_CURRENT_BINARY_DIR}/xr-hands")
file(MAKE_DIRECTORY "${overlay}")
set(patchfile "${ROOT}/cmake/xr64-hands.patch")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${patchfile}")
foreach(source src/xr.cpp src/xr_hand_input.cpp include/xr.hpp include/xr_hand_input.hpp)
  get_filename_component(name "${source}" NAME)
  configure_file("${XR64_SOURCE_DIR}/${source}" "${overlay}/${name}" COPYONLY)
endforeach()
execute_process(
  COMMAND "${PATCH_EXECUTABLE}" --batch --fuzz=0 -p1 -i "${patchfile}"
  WORKING_DIRECTORY "${overlay}"
  COMMAND_ERROR_IS_FATAL ANY)

add_library(xrengine_quest STATIC
  "${XR64_SOURCE_DIR}/src/collision.cpp"
  "${XR64_SOURCE_DIR}/src/md3.cpp"
  "${XR64_SOURCE_DIR}/src/mesh_renderer.cpp"
  "${XR64_SOURCE_DIR}/src/wav.cpp"
  "${overlay}/xr.cpp"
  "${overlay}/xr_hand_input.cpp")
target_compile_definitions(xrengine_quest PRIVATE TEMPEST_OPENXR=1)
target_include_directories(xrengine_quest BEFORE PUBLIC "${overlay}")
target_include_directories(xrengine_quest PUBLIC "${XR64_SOURCE_DIR}/include")
target_link_libraries(xrengine_quest PUBLIC SDL2::SDL2 quest_openxr EGL GLESv3 android log)

add_library(vhunt SHARED
  "${ROOT}/src/main.cpp"
  "${ROOT}/src/headset.cpp"
  "${ROOT}/src/weather.cpp"
  "${ROOT}/src/atmosphere.cpp"
  "${ROOT}/src/equipment.cpp"
  "${ROOT}/src/firearms.cpp"
  "${ROOT}/src/anatomy.cpp"
  "${ROOT}/src/simulation.cpp"
  "${ROOT}/src/sim_test.cpp"
  "${ROOT}/src/save_game.cpp"
  "${ROOT}/src/art.cpp"
  "${ROOT}/src/weapon_art.cpp"
  "${ROOT}/src/vr_menu.cpp"
  "${ROOT}/src/wardrobe.cpp"
  "${ROOT}/src/lodge.cpp"
  "${ROOT}/src/field_map.cpp"
  "${ROOT}/src/binoculars.cpp"
  "${ROOT}/src/hunting_lure.cpp"
  "${ROOT}/src/gloves.cpp"
  "${ROOT}/src/sound.cpp"
  "${ROOT}/src/effects.cpp"
  "${ROOT}/habitat/habitat.cpp")
target_include_directories(vhunt PRIVATE
  "${overlay}"
  "${ROOT}"
  "${IRON_DEPS}/json/include")
target_compile_definitions(vhunt PRIVATE VH_ASSETS="assets")
target_compile_options(vhunt PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(vhunt PRIVATE xrengine_quest SDL2::SDL2 quest_openxr EGL GLESv3 android log)
