cmake_minimum_required(VERSION 3.16)
project(gz_wake)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  message(STATUS "No CMAKE_BUILD_TYPE given; defaulting to RelWithDebInfo")
  set(CMAKE_BUILD_TYPE RelWithDebInfo CACHE STRING "Build type" FORCE)
  set_property(CACHE CMAKE_BUILD_TYPE PROPERTY
    STRINGS Debug Release RelWithDebInfo MinSizeRel)
endif()

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
  set(CMAKE_CXX_EXTENSIONS OFF)
endif()

find_package(ament_cmake REQUIRED)
find_package(gz_sim_vendor REQUIRED)
find_package(gz-sim REQUIRED)
find_package(gz_plugin_vendor REQUIRED)
find_package(gz-plugin REQUIRED COMPONENTS register)
find_package(gz_math_vendor REQUIRED)
find_package(gz-math REQUIRED)
find_package(gz_common_vendor REQUIRED)
find_package(gz-common REQUIRED)
if(BUILD_TESTING)
  # The system test spawns a vehicle through the world's create service.
  find_package(gz_transport_vendor REQUIRED)
  find_package(gz-transport REQUIRED)
  find_package(gz_msgs_vendor REQUIRED)
  find_package(gz-msgs REQUIRED)
endif()

# The core: the wake field, the wakes of a world, the component.
add_library(${PROJECT_NAME} SHARED
  src/components.cc
  src/Fft2.cc
  src/Wake.cc
  src/WakeField.cc
  src/WakeHeights.cc
)
target_include_directories(${PROJECT_NAME}
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
target_link_libraries(${PROJECT_NAME}
  PUBLIC
    gz-sim::core
    gz-math::gz-math
)
# The FFT's butterflies run along whole rows; GCC vectorizes them at -O2
# only with the dynamic cost model (4x faster: 0.5 ms a 256x256 step).
if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
  set_source_files_properties(src/Fft2.cc PROPERTIES
    COMPILE_OPTIONS "-fvect-cost-model=dynamic")
endif()

# The model plugin that marks a vehicle as leaving a wake.
add_library(gz-maritime-wake-system SHARED
  src/systems/Wake.cc
  src/systems/WakeWaves.cc
)
find_package(Threads REQUIRED)
target_link_libraries(gz-maritime-wake-system
  PRIVATE
    ${PROJECT_NAME}
    Threads::Threads
    gz-plugin::register
    gz-common::gz-common)

install(DIRECTORY include/ DESTINATION include)
install(
  TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(TARGETS gz-maritime-wake-system
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  set(ament_cmake_uncrustify_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(wake_core_test test/wake_core_test.cc TIMEOUT 300)
  if(TARGET wake_core_test)
    target_link_libraries(wake_core_test ${PROJECT_NAME})
    target_include_directories(wake_core_test PRIVATE src)
  endif()

  ament_add_gtest(wake_test test/wake_test.cc TIMEOUT 300)
  if(TARGET wake_test)
    target_compile_definitions(wake_test PRIVATE
      "TEST_WORLD_DIR=\"${CMAKE_CURRENT_SOURCE_DIR}/test/worlds\"")
    target_link_libraries(wake_test ${PROJECT_NAME}
      gz-transport::core
      gz-msgs::core)
    set_tests_properties(wake_test PROPERTIES
      ENVIRONMENT
      "GZ_SIM_SYSTEM_PLUGIN_PATH=${CMAKE_CURRENT_BINARY_DIR}:$ENV{GZ_SIM_SYSTEM_PLUGIN_PATH}")
  endif()
endif()

ament_environment_hooks("hooks/hook.dsv.in")
ament_environment_hooks("hooks/hook.sh.in")
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_include_directories(include)
ament_export_dependencies(gz_sim_vendor gz-sim gz_math_vendor gz-math)
ament_package()
