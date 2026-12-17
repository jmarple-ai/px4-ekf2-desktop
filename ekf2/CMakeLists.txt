cmake_minimum_required(VERSION 3.18)
project(ekf2_standalone VERSION 1.17.0 LANGUAGES CXX)

set(px4 "${CMAKE_CURRENT_SOURCE_DIR}/px4_ekf2/src")
set(ekf "${px4}/modules/ekf2/EKF")

# Verify that the PX4 files are the unmodified v1.17.0 sources.
file(STRINGS "${CMAKE_CURRENT_SOURCE_DIR}/SHA256SUMS" pins)
foreach(pin IN LISTS pins)
  string(SUBSTRING "${pin}" 0 64 expected)
  string(SUBSTRING "${pin}" 66 -1 path)
  file(SHA256 "${CMAKE_CURRENT_SOURCE_DIR}/${path}" actual)
  if(NOT actual STREQUAL expected)
    message(FATAL_ERROR "Unexpected PX4 source: ${path}")
  endif()
endforeach()

# One PX4 file is compiled from a patched copy in the build tree. Everything else is compiled in place.
function(ekf2_standalone_patch source output from to)
  file(READ "${source}" text)
  string(FIND "${text}" "${from}" found)
  if(found LESS 0)
    message(FATAL_ERROR "Expected PX4 v1.17.0 text in ${source}")
  endif()
  string(REPLACE "${from}" "${to}" text "${text}")
  file(CONFIGURE OUTPUT "${output}" CONTENT "${text}" @ONLY NEWLINE_STYLE UNIX)
  set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${source}")
endfunction()

# The destructor also frees the system flag buffer, which v1.17.0 leaks.
set(interface_source "${ekf}/estimator_interface.cpp")
set(interface_patched "${CMAKE_CURRENT_BINARY_DIR}/patched/estimator_interface.cpp")
set(dtor "EstimatorInterface::~EstimatorInterface()\n{")
ekf2_standalone_patch("${interface_source}" "${interface_patched}" "${dtor}" "${dtor}\n\tdelete _system_flag_buffer;")

file(GLOB_RECURSE sources CONFIGURE_DEPENDS "${ekf}/*.cpp")
list(REMOVE_ITEM sources "${interface_source}")
add_library(ekf2_standalone_core STATIC ekf2_standalone.cpp ${sources} "${interface_patched}"
  "${px4}/lib/geo/geo.cpp" "${px4}/lib/atmosphere/atmosphere.cpp"
  "${px4}/lib/lat_lon_alt/lat_lon_alt.cpp" "${px4}/lib/world_magnetic_model/geo_mag_declination.cpp")
add_library(ekf2_standalone::core ALIAS ekf2_standalone_core)
set_target_properties(ekf2_standalone_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_compile_features(ekf2_standalone_core PUBLIC cxx_std_17)
# px4_stubs/ supplies the headers that the PX4 build environment normally generates or provides.
target_include_directories(ekf2_standalone_core PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include" "${CMAKE_CURRENT_SOURCE_DIR}/px4_stubs"
  "${ekf}" "${ekf}/python" "${px4}" "${px4}/lib" "${px4}/lib/matrix")
# MODULE_NAME sends the EKF's messages through px4_stubs/px4_platform_common/log.h.
target_compile_definitions(ekf2_standalone_core PUBLIC MODULE_NAME="ekf2"
  CONFIG_EKF2_GNSS CONFIG_EKF2_GNSS_YAW CONFIG_EKF2_BAROMETER CONFIG_EKF2_BARO_COMPENSATION CONFIG_EKF2_MAGNETOMETER
  CONFIG_EKF2_GRAVITY_FUSION CONFIG_EKF2_TERRAIN CONFIG_EKF2_EXTERNAL_VISION
  CONFIG_EKF2_AIRSPEED CONFIG_EKF2_AUXVEL CONFIG_EKF2_DRAG_FUSION CONFIG_EKF2_OPTICAL_FLOW
  CONFIG_EKF2_RANGE_FINDER CONFIG_EKF2_SIDESLIP CONFIG_EKF2_WIND)
if(MSVC)
  target_compile_options(ekf2_standalone_core PUBLIC "$<$<COMPILE_LANGUAGE:CXX>:/utf-8;/Zc:preprocessor;/bigobj;/FIcinttypes>")
  target_compile_definitions(ekf2_standalone_core PUBLIC _USE_MATH_DEFINES NOMINMAX)
else()
  target_compile_options(ekf2_standalone_core PUBLIC "$<$<COMPILE_LANGUAGE:CXX>:-fno-strict-aliasing;-fno-associative-math;-include;cinttypes>")
endif()

# Optional library. Linking the core alone does not build or run a publisher.
include(uorb/adapter.cmake)
px4_ekf2_add_uorb_adapter(px4_ekf2_uorb ekf2_standalone::core)
add_library(PX4::ekf2_uorb ALIAS px4_ekf2_uorb)
add_library(ekf2_standalone::uorb ALIAS px4_ekf2_uorb)
target_sources(px4_ekf2_uorb PRIVATE uorb/replay_publications.cpp)
