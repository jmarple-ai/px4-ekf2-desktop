cmake_minimum_required(VERSION 3.18)

add_executable(ekf2_replay
  main.cpp run_ekf2.cpp)
set_target_properties(ekf2_replay PROPERTIES OUTPUT_NAME ekf2-replay)
target_include_directories(ekf2_replay PRIVATE .)
target_link_libraries(ekf2_replay PRIVATE ekf2_standalone::core)
if(MSVC)
  target_compile_options(ekf2_replay PRIVATE /utf-8 /bigobj)
endif()
