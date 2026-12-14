# The upstream XR session and its hand tracker are separate modules. Apply
# the integration to build-local sources so other XR64 games keep their ABI.
if(NOT TARGET xrengine-openxr)
  message(FATAL_ERROR "Alder Beck requires XR64 OpenXR, SDL2, EGL, GLX and X11 development files")
endif()
find_program(PATCH_EXECUTABLE patch REQUIRED)
set(overlay "${CMAKE_CURRENT_BINARY_DIR}/xr-hands")
file(MAKE_DIRECTORY "${overlay}")
set(patchfile "${CMAKE_CURRENT_SOURCE_DIR}/cmake/xr64-hands.patch")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${patchfile}")
foreach(source src/xr.cpp src/xr_hand_input.cpp include/xr.hpp include/xr_hand_input.hpp)
  get_filename_component(name "${source}" NAME)
  configure_file("${XR64_SOURCE_DIR}/${source}" "${overlay}/${name}" COPYONLY)
endforeach()
execute_process(COMMAND "${PATCH_EXECUTABLE}" --batch --fuzz=0 -p1 -i "${patchfile}"
                WORKING_DIRECTORY "${overlay}" COMMAND_ERROR_IS_FATAL ANY)
set_property(TARGET xrengine-openxr PROPERTY SOURCES "${overlay}/xr.cpp" "${overlay}/xr_hand_input.cpp")
target_include_directories(xrengine-openxr BEFORE PUBLIC "${overlay}")
