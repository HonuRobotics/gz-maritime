cmake_minimum_required(VERSION 3.16)
project(gz_water_optics)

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
find_package(gz_transport_vendor REQUIRED)
find_package(gz-transport REQUIRED)
find_package(gz_msgs_vendor REQUIRED)
find_package(gz-msgs REQUIRED)
find_package(gz_waves REQUIRED)

# --------------------------------------------------------------------------
# Core library: the water's optics as a recipe (the WaterOptics component),
# the Jerlov table, the resolution of a world's request into optics, and the
# sampler any system uses to ask the water at a point. Every plugin that
# reads or writes the optics links it, so the component is registered in
# whichever process loads one.
# --------------------------------------------------------------------------
add_library(${PROJECT_NAME} SHARED
  src/components.cc
  src/Jerlov.cc
  src/Silt.cc
  src/Sunlight.cc
  src/WaterOptics.cc
  src/WaterOpticsSampler.cc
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
  PRIVATE
    gz_waves::gz_waves
)

# --------------------------------------------------------------------------
# The water optics system: owns the recipe, takes changes on a topic and
# publishes it as ground truth.
# --------------------------------------------------------------------------
add_library(gz-maritime-water-optics-system SHARED
  src/systems/WaterOptics.cc
)
target_link_libraries(gz-maritime-water-optics-system
  PRIVATE
    ${PROJECT_NAME}
    gz-plugin::register
    gz-common::gz-common
    gz-transport::core
    gz-msgs::core)

install(DIRECTORY include/ DESTINATION include)
install(
  TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
# The silt in the water: the world's clouds, and a vehicle's thrusters
# stirring them up. Two plugins in one library.
add_library(gz-maritime-silt-system SHARED
  src/systems/Silt.cc
)

target_link_libraries(gz-maritime-silt-system
  PRIVATE
    ${PROJECT_NAME}
    gz-plugin::register
    gz-common::gz-common
    gz-transport::core
    gz-msgs::core)

install(TARGETS gz-maritime-water-optics-system gz-maritime-silt-system
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  set(ament_cmake_uncrustify_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)

  # The table, the resolution and the sampler, without a running world.
  ament_add_gtest(water_optics_core_test test/water_optics_core_test.cc)
  if(TARGET water_optics_core_test)
    target_link_libraries(water_optics_core_test ${PROJECT_NAME}
      gz_waves::gz_waves)
    # The docs it checks: the reference page and this package's README.
    target_compile_definitions(water_optics_core_test PRIVATE
      "DOCS_REFERENCE=\"${CMAKE_CURRENT_SOURCE_DIR}/../docs/reference/launch-and-world.md\""
      "PACKAGE_README=\"${CMAKE_CURRENT_SOURCE_DIR}/README.md\"")
  endif()

  # The system in running worlds: the recipe, the set topic, the ground
  # truth, and depth below a wave.
  ament_add_gtest(water_optics_test test/water_optics_test.cc TIMEOUT 300)
  if(TARGET water_optics_test)
    target_compile_definitions(water_optics_test PRIVATE
      "TEST_WORLD_DIR=\"${CMAKE_CURRENT_SOURCE_DIR}/test/worlds\"")
    target_link_libraries(water_optics_test
      ${PROJECT_NAME}
      gz_waves::gz_waves
      gz-transport::core
      gz-msgs::core)
    # The plugin library is loaded by name from the build tree so the test
    # runs before install; the wave engine comes from the install. The test
    # takes a transport partition of its own, with its process id.
    set_tests_properties(water_optics_test PROPERTIES
      ENVIRONMENT
      "GZ_SIM_SYSTEM_PLUGIN_PATH=${CMAKE_CURRENT_BINARY_DIR}:$ENV{GZ_SIM_SYSTEM_PLUGIN_PATH}")
  endif()

  # The plan's figures, regenerated from the Jerlov table, are the committed
  # ones (skipped with another matplotlib than the one they were drawn with).
  # The silt: its clouds without a world, and the two systems in one
  ament_add_gtest(silt_core_test test/silt_core_test.cc)
  if(TARGET silt_core_test)
    target_link_libraries(silt_core_test ${PROJECT_NAME})
  endif()

  ament_add_gtest(silt_test test/silt_test.cc TIMEOUT 300)
  if(TARGET silt_test)
    target_compile_definitions(silt_test PRIVATE
      "TEST_WORLD_DIR=\"${CMAKE_CURRENT_SOURCE_DIR}/test/worlds\"")
    target_link_libraries(silt_test
      ${PROJECT_NAME}
      gz-transport::core
      gz-msgs::core)
    set_tests_properties(silt_test PROPERTIES
      ENVIRONMENT
      "GZ_SIM_SYSTEM_PLUGIN_PATH=${CMAKE_CURRENT_BINARY_DIR}:$ENV{GZ_SIM_SYSTEM_PLUGIN_PATH}")
  endif()

  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_figures test/test_figures.py TIMEOUT 120)
endif()

# GZ_SIM_SYSTEM_PLUGIN_PATH hook so gz-sim finds the system plugin library in
# an isolated colcon layout.
ament_environment_hooks("hooks/hook.dsv.in")
ament_environment_hooks("hooks/hook.sh.in")

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_include_directories(include)
# The library's public targets link gz-sim::core and gz-math::gz-math, so a
# consumer's find_package(gz_water_optics) must find them too.
ament_export_dependencies(gz_sim_vendor gz-sim gz_math_vendor gz-math)

ament_package()
