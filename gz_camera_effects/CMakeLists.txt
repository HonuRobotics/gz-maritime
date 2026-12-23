cmake_minimum_required(VERSION 3.16)
project(gz_camera_effects)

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
find_package(gz_rendering_vendor REQUIRED)
find_package(gz-rendering REQUIRED COMPONENTS ogre2)
# The renderer's OpenGL, for the bridge alone: it compiles a pass's shaders
# before Ogre draws with them.
find_package(OpenGL REQUIRED COMPONENTS OpenGL)

# The Ogre Next headers, for the bridge alone.
get_target_property(_ogre2_incs gz-rendering::ogre2 INTERFACE_INCLUDE_DIRECTORIES)

# A cached OGRE_NEXT_INCLUDE_DIR can go stale (e.g. the vendor was uninstalled);
# find_path would keep the old value even though the dir is gone. Drop it first
# so the search below re-runs whenever OgreRoot.h is no longer where we cached.
if(OGRE_NEXT_INCLUDE_DIR AND NOT EXISTS "${OGRE_NEXT_INCLUDE_DIR}/OgreRoot.h")
  unset(OGRE_NEXT_INCLUDE_DIR CACHE)
endif()

# Pass 1: vendor / target-hinted headers only. NO_DEFAULT_PATH skips the system
# dirs so a stray /usr/include/OGRE-2.x (a plain libogre-next-dev) can't shadow
# the gz vendor copy that gz-rendering-ogre2 was actually built against — mixing
# patch versions silently swaps in the slow Hlms/barrier paths.
find_path(OGRE_NEXT_INCLUDE_DIR
  NAMES OgreRoot.h
  HINTS ${_ogre2_incs}
  PATHS /opt/ros/$ENV{ROS_DISTRO}/opt/gz_ogre_next_vendor/include
  PATH_SUFFIXES OGRE-Next OGRE-2.4 OGRE-2.3
  NO_DEFAULT_PATH
)
# Pass 2: fall back to the system paths (a plain libogre-next-dev with no vendor
# present). Only runs when pass 1 left OGRE_NEXT_INCLUDE_DIR unset.
find_path(OGRE_NEXT_INCLUDE_DIR
  NAMES OgreRoot.h
  PATH_SUFFIXES OGRE-Next OGRE-2.4 OGRE-2.3
)
if(NOT OGRE_NEXT_INCLUDE_DIR)
  message(FATAL_ERROR
    "OGRE-Next headers (OgreRoot.h) not found. Install libogre-next-dev or the "
    "gz_ogre_next_vendor package.")
endif()
message(STATUS "Ogre Next headers: ${OGRE_NEXT_INCLUDE_DIR}")

# The effects' own maths: no Gazebo systems, no renderer.
add_library(${PROJECT_NAME}_core STATIC
  src/Glare.cc
  src/Pipeline.cc
)
set_target_properties(${PROJECT_NAME}_core PROPERTIES
  POSITION_INDEPENDENT_CODE ON)
target_include_directories(${PROJECT_NAME}_core
  PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include
)
target_link_libraries(${PROJECT_NAME}_core PUBLIC gz-math::gz-math)

# The Ogre bridge: the only target that links gz-rendering's ogre2
# component. The client loads it with dlopen (see gz_waves_rendering).
add_library(camera-pass-ogre2-bridge SHARED
  src/systems/Ogre2CameraPassBridge.cc)
target_link_libraries(camera-pass-ogre2-bridge PRIVATE
  gz-rendering::gz-rendering gz-rendering::ogre2 gz-common::gz-common
  OpenGL::OpenGL)
target_include_directories(camera-pass-ogre2-bridge SYSTEM PRIVATE
  ${OGRE_NEXT_INCLUDE_DIR})
target_compile_definitions(camera-pass-ogre2-bridge PRIVATE
  OGRE_IGNORE_UNKNOWN_DEBUG)
install(TARGETS camera-pass-ogre2-bridge LIBRARY DESTINATION lib)

install(DIRECTORY share/shaders DESTINATION share/${PROJECT_NAME})

# The pass's client: what a system inside a camera sensor links to put a
# full screen pass on its camera through the bridge. This package's systems
# use it, and other packages' (gz_lens_drops). Never link gz-rendering's
# ogre2 component here.
add_library(${PROJECT_NAME} SHARED
  src/systems/CameraPassClient.cc
)
target_compile_definitions(${PROJECT_NAME} PRIVATE
  "CAMERA_EFFECTS_SHADER_DIR=\"${CMAKE_INSTALL_PREFIX}/share/${PROJECT_NAME}/shaders\"")
target_include_directories(${PROJECT_NAME}
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
target_link_libraries(${PROJECT_NAME}
  PUBLIC
    gz-sim::core
  PRIVATE
    gz-rendering::gz-rendering
    gz-common::gz-common
    gz-transport::core
    ${CMAKE_DL_LIBS})
install(FILES include/gz/sim/camera_effects/CameraPassClient.hh
  DESTINATION include/gz/sim/camera_effects)
install(
  TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

# The systems, one library: each effect a plugin of its own in it.
add_library(gz-maritime-camera-effects-system SHARED
  src/systems/CameraGlare.cc
  src/systems/CameraPipeline.cc
)
target_link_libraries(gz-maritime-camera-effects-system PRIVATE
  ${PROJECT_NAME}
  ${PROJECT_NAME}_core
  gz-sim::core
  gz-plugin::register
  gz-common::gz-common
  gz-transport::core
  gz-msgs::core)
install(TARGETS gz-maritime-camera-effects-system
  LIBRARY DESTINATION lib RUNTIME DESTINATION bin)

ament_environment_hooks("hooks/hook.dsv.in")
ament_environment_hooks("hooks/hook.sh.in")

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  set(ament_cmake_uncrustify_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)

  # The maths without a world
  ament_add_gtest(glare_test test/glare_test.cc)
  if(TARGET glare_test)
    target_link_libraries(glare_test ${PROJECT_NAME}_core)
  endif()
  ament_add_gtest(pipeline_test test/pipeline_test.cc)
  if(TARGET pipeline_test)
    target_link_libraries(pipeline_test ${PROJECT_NAME}_core)
  endif()

  # A test system that makes cameras as gz_sensors_rosidl_buffer does, for
  # the pass on them; not installed
  add_library(twin-cameras-test-system SHARED test/TwinCameras.cc)
  target_link_libraries(twin-cameras-test-system
    gz-sim::core
    gz-plugin::register
    gz-rendering::gz-rendering
    gz-common::gz-common
    gz-transport::core
    gz-msgs::core)

  # A test system with a pass that has a map, drawn once, and its shaders
  # in one folder; not installed
  set(_map_pass_shaders ${CMAKE_CURRENT_BINARY_DIR}/test_shaders)
  configure_file(share/shaders/camera_pass_vs_330.glsl
    ${_map_pass_shaders}/camera_pass_vs_330.glsl COPYONLY)
  configure_file(test/shaders/map_pass_fs_330.glsl
    ${_map_pass_shaders}/map_pass_fs_330.glsl COPYONLY)
  add_library(map-pass-test-system SHARED test/MapPass.cc)
  target_compile_definitions(map-pass-test-system PRIVATE
    "MAP_PASS_SHADER_DIR=\"${_map_pass_shaders}\"")
  target_link_libraries(map-pass-test-system
    ${PROJECT_NAME}
    gz-sim::core
    gz-plugin::register
    gz-transport::core
    gz-msgs::core)

  # The systems in worlds that do not render, and in ones that do (those
  # need a GPU and skip without one)
  ament_add_gtest(camera_effects_test test/camera_effects_test.cc
    TIMEOUT 300 SKIP_LINKING_MAIN_LIBRARIES)
  if(TARGET camera_effects_test)
    target_compile_definitions(camera_effects_test PRIVATE
      "TEST_WORLD_DIR=\"${CMAKE_CURRENT_SOURCE_DIR}/test/worlds\""
      "TEST_SHADER_DIR=\"${CMAKE_CURRENT_SOURCE_DIR}/share/shaders\""
      "TEST_BROKEN_SHADER_DIR=\"${CMAKE_CURRENT_SOURCE_DIR}/test/broken_shaders\"")
    target_link_libraries(camera_effects_test
      gz-sim::core gz-transport::core gz-msgs::core)
    add_dependencies(camera_effects_test twin-cameras-test-system
      map-pass-test-system)
    set_tests_properties(camera_effects_test PROPERTIES
      ENVIRONMENT
        "GZ_SIM_SYSTEM_PLUGIN_PATH=${CMAKE_CURRENT_BINARY_DIR};LD_LIBRARY_PATH=${CMAKE_CURRENT_BINARY_DIR}:$ENV{LD_LIBRARY_PATH};GZ_CAMERA_EFFECTS_SHADER_PATH=${CMAKE_CURRENT_SOURCE_DIR}/share/shaders")
  endif()
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_include_directories(include)
# The exported target links gz-sim::core, which gz_sim_vendor's own config
# does not define: a package that finds only this one gets gz-sim as well.
ament_export_dependencies(gz_sim_vendor gz-sim)

ament_package()
