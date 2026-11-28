cmake_minimum_required(VERSION 3.16)
project(gz_lens_drops)

# A plain colcon build sets no build type, which compiles the hot paths
# without optimization. Default to an optimized build with debug info;
# an explicit -DCMAKE_BUILD_TYPE always wins.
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

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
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
find_package(gz_wind REQUIRED)
# The render pass on the camera, and the Ogre Next bridge behind it
find_package(gz_camera_effects REQUIRED)
find_package(gz_waves REQUIRED)
find_package(gz_atmosphere REQUIRED)

# The drop model and its map: no Gazebo, no renderer. A static library the
# system and the tests link; nothing outside this package uses it, so no
# header is installed and no ABI is promised.
add_library(${PROJECT_NAME}_core STATIC
  src/DropMap.cc
  src/Drops.cc
  src/Film.cc
  src/Sea.cc
)
set_target_properties(${PROJECT_NAME}_core PROPERTIES
  POSITION_INDEPENDENT_CODE ON)
target_include_directories(${PROJECT_NAME}_core
  PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include
)

install(DIRECTORY share/shaders DESTINATION share/${PROJECT_NAME})

# --------------------------------------------------------------------------
# The system: inside a camera sensor, it steps the drops and hands the
# camera a render pass through gz_camera_effects' client, which loads the
# Ogre Next bridge. Never link gz-rendering::ogre2 here.
# --------------------------------------------------------------------------
add_library(gz-maritime-lens-drops-system SHARED src/systems/LensDrops.cc)
target_compile_definitions(gz-maritime-lens-drops-system PRIVATE
  "LENS_DROPS_SHADER_DIR=\"${CMAKE_INSTALL_PREFIX}/share/${PROJECT_NAME}/shaders\"")
target_link_libraries(gz-maritime-lens-drops-system PRIVATE
  ${PROJECT_NAME}_core
  gz_wind::gz_wind
  gz_camera_effects::gz_camera_effects
  gz_waves::gz_waves
  gz_atmosphere::gz_atmosphere
  gz-sim::core
  gz-plugin::register
  gz-common::gz-common
  gz-transport::core
  gz-msgs::core)
install(TARGETS gz-maritime-lens-drops-system
  LIBRARY DESTINATION lib RUNTIME DESTINATION bin)

# GZ_SIM_SYSTEM_PLUGIN_PATH, so gz-sim finds the system in an isolated
# colcon layout too, not only through another package's hook in a merged
# one. The shaders' path is compiled in.
ament_environment_hooks("hooks/hook.dsv.in")
ament_environment_hooks("hooks/hook.sh.in")

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  set(ament_cmake_uncrustify_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)

  # The drop model, without a world or a renderer.
  ament_add_gtest(lens_drops_core_test test/lens_drops_core_test.cc)
  if(TARGET lens_drops_core_test)
    target_link_libraries(lens_drops_core_test ${PROJECT_NAME}_core)
  endif()

  # The drop map, on the CPU.
  # Sea water on the lens: spray, a wave over it, salt, and the watcher
  ament_add_gtest(lens_sea_test test/lens_sea_test.cc)
  if(TARGET lens_sea_test)
    target_link_libraries(lens_sea_test ${PROJECT_NAME}_core)
  endif()

  # The films on the port: condensation and growth
  ament_add_gtest(lens_film_test test/lens_film_test.cc)
  if(TARGET lens_film_test)
    target_link_libraries(lens_film_test ${PROJECT_NAME}_core)
  endif()

  ament_add_gtest(drop_map_test test/drop_map_test.cc)
  if(TARGET drop_map_test)
    target_link_libraries(drop_map_test ${PROJECT_NAME}_core)
  endif()

  # The system in a world that does not render. The test sets a
  # GZ_PARTITION of its own in its main, one per process.
  ament_add_gtest(lens_drops_test test/lens_drops_test.cc TIMEOUT 120
    SKIP_LINKING_MAIN_LIBRARIES)
  if(TARGET lens_drops_test)
    target_compile_definitions(lens_drops_test PRIVATE
      "TEST_WORLD_DIR=\"${CMAKE_CURRENT_SOURCE_DIR}/test/worlds\"")
    target_link_libraries(lens_drops_test
      gz-sim::core gz-transport::core gz-msgs::core)
    # The system is loaded by name from the build tree, so the test runs
    # before install; the wind's, the atmosphere's and, from the
    # environment, the waves' systems from wherever they are installed,
    # merged or not.
    # The pose world runs the world's wind too, from gz_wind's lib.
    set_tests_properties(lens_drops_test PROPERTIES
      ENVIRONMENT
        "GZ_SIM_SYSTEM_PLUGIN_PATH=${CMAKE_CURRENT_BINARY_DIR}:${gz_wind_DIR}/../../../lib:${gz_atmosphere_DIR}/../../../lib:$ENV{GZ_SIM_SYSTEM_PLUGIN_PATH}")
  endif()

  # The drops show in a camera's images. Needs a GPU; skips without one,
  # unless GZ_LENS_DROPS_EXPECT_GPU is set, when it fails.
  # The shaders are found in the source tree; the bridge, and the glare
  # that shares a camera with the drops, in gz_camera_effects' lib.
  ament_add_gtest(lens_drops_camera_test test/lens_drops_camera_test.cc
    TIMEOUT 300 SKIP_LINKING_MAIN_LIBRARIES)
  if(TARGET lens_drops_camera_test)
    target_compile_definitions(lens_drops_camera_test PRIVATE
      "TEST_WORLD_DIR=\"${CMAKE_CURRENT_SOURCE_DIR}/test/worlds\""
      "TEST_SHADER_DIR=\"${CMAKE_CURRENT_SOURCE_DIR}/share/shaders\""
      "TEST_BROKEN_SHADER_DIR=\"${CMAKE_CURRENT_SOURCE_DIR}/test/broken_shaders\"")
    target_link_libraries(lens_drops_camera_test
      gz-sim::core gz-transport::core gz-msgs::core)
    set(_camera_effects_lib "${gz_camera_effects_DIR}/../../../lib")
    set(_camera_test_env
      "GZ_SIM_SYSTEM_PLUGIN_PATH=${CMAKE_CURRENT_BINARY_DIR}:${_camera_effects_lib}"
      "LD_LIBRARY_PATH=${_camera_effects_lib}:$ENV{LD_LIBRARY_PATH}"
      "GZ_LENS_DROPS_SHADER_PATH=${CMAKE_CURRENT_SOURCE_DIR}/share/shaders")
    set_tests_properties(lens_drops_camera_test PROPERTIES
      ENVIRONMENT "${_camera_test_env}")
  endif()
endif()

ament_package()
