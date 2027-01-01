# Tools for the semi-manual verification of the FFT wave field (README.md).
# A project of its own, not part of the package's build or tests.
cmake_minimum_required(VERSION 3.16)
project(wave_verification CXX)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE RelWithDebInfo)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra)

find_package(gz_sim_vendor REQUIRED)
find_package(gz-sim REQUIRED)
find_package(gz_waves REQUIRED)
find_package(gz_waves_provider_fft REQUIRED)
find_package(ehukai REQUIRED)

add_executable(wave_recorder wave_recorder.cc)
target_link_libraries(wave_recorder
  gz_waves::gz_waves gz_waves_provider_fft::gz-waves-provider-fft
  ehukai::ehukai)

add_executable(gazebo_recorder gazebo_recorder.cc)
target_link_libraries(gazebo_recorder gz_waves::gz_waves gz-sim::core)
