cmake_minimum_required(VERSION 3.16)
project(gz_maritime_gui)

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
find_package(gz-sim REQUIRED COMPONENTS gui)
find_package(gz_gui_vendor REQUIRED)
find_package(gz-gui REQUIRED)
find_package(gz_transport_vendor REQUIRED)
find_package(gz-transport REQUIRED)
find_package(gz_msgs_vendor REQUIRED)
find_package(gz-msgs REQUIRED)
find_package(gz_wind REQUIRED)
find_package(gz_ocean_current REQUIRED)
find_package(gz_locator_pinger REQUIRED)

find_package(tinyxml2 REQUIRED)

# --------------------------------------------------------------------------
# Core library, no Qt: reading the wind and the ocean current from their
# recipes, the messages that change them, the arrows that draw them, telling
# a refused change from an applied one, each field's rates and colours, and
# a panel's control of a field (its topic, the state service, steering) and
# its drawing, apart.
# --------------------------------------------------------------------------
add_library(${PROJECT_NAME}_core SHARED
  src/LocatorPinger.cc
  src/Fields.cc
  src/FieldControl.cc
  src/FieldDrawing.cc
  src/FieldSpec.cc
  src/Flow.cc
  src/MarkerLayer.cc
  src/Presets.cc
  src/Vessels.cc
  src/WindSock.cc
)
target_include_directories(${PROJECT_NAME}_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(${PROJECT_NAME}_core
  PUBLIC
    gz-sim::core
    gz-msgs::core
    gz_wind::gz_wind
    gz_ocean_current::gz_ocean_current
    gz_locator_pinger::gz_locator_pinger
  PRIVATE
    gz-transport::core
    tinyxml2::tinyxml2
)

# --------------------------------------------------------------------------
# The GUI plugins, one per field. A library's name is the name a
# <plugin filename="..."> in a world's <gui> block uses, and its QML sits in
# its .qrc under the same name.
# --------------------------------------------------------------------------
find_package(Qt6 REQUIRED COMPONENTS Core Quick QuickControls2)
set(gui_plugins OceanCurrentPanel WindPanel ScenarioPanel LocatorPingerPanel)
foreach(plugin ${gui_plugins})
  # moc by hand: AUTOMOC does not take .hh files as headers.
  qt6_wrap_cpp(${plugin}_moc src/${plugin}.hh)
  qt6_add_resources(${plugin}_rcc src/${plugin}.qrc)
  add_library(${plugin} SHARED
    src/${plugin}.cc
    ${${plugin}_moc}
    ${${plugin}_rcc}
  )
  target_link_libraries(${plugin}
    PRIVATE
      ${PROJECT_NAME}_core
      gz-sim::gui
      gz-gui::gz-gui
      tinyxml2::tinyxml2
  )
endforeach()

# The core library is exported with its headers, so another GUI plugin can
# link gz_maritime_gui::gz_maritime_gui_core.
install(DIRECTORY include/ DESTINATION include)
install(TARGETS ${PROJECT_NAME}_core
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
# The plugins in a folder of their own: the GUI's plugin menu lists every
# library on GZ_GUI_PLUGIN_PATH, and a merged install puts every package's
# libraries in lib.
install(TARGETS ${gui_plugins}
  LIBRARY DESTINATION lib/${PROJECT_NAME}
  RUNTIME DESTINATION bin)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  set(ament_cmake_uncrustify_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)

  # The core library, without a GUI.
  ament_add_gtest(fields_test test/fields_test.cc)
  if(TARGET fields_test)
    target_link_libraries(fields_test ${PROJECT_NAME}_core tinyxml2::tinyxml2)
  endif()

  # A panel's control of a field, against a fake server and state service.
  ament_add_gtest(field_control_test test/field_control_test.cc)
  if(TARGET field_control_test)
    target_link_libraries(field_control_test ${PROJECT_NAME}_core
      gz-transport::core)
    set_tests_properties(field_control_test PROPERTIES
      ENVIRONMENT "GZ_PARTITION=gz_maritime_gui_field_control_test")
  endif()

  # A panel's drawing of a field, against a fake MarkerManager.
  ament_add_gtest(field_drawing_test test/field_drawing_test.cc)
  if(TARGET field_drawing_test)
    target_link_libraries(field_drawing_test ${PROJECT_NAME}_core
      gz-transport::core tinyxml2::tinyxml2)
    set_tests_properties(field_drawing_test PROPERTIES
      ENVIRONMENT "GZ_PARTITION=gz_maritime_gui_field_drawing_test")
  endif()

  # The plugin in a running GUI, from the build tree.
  ament_add_gtest(locator_pinger_drawing_test test/locator_pinger_drawing_test.cc)
  if(TARGET locator_pinger_drawing_test)
    target_link_libraries(locator_pinger_drawing_test ${PROJECT_NAME}_core
      gz-transport::core)
    set_tests_properties(locator_pinger_drawing_test PROPERTIES
      ENVIRONMENT "GZ_PARTITION=gz_maritime_gui_locator_pinger_drawing_test")
  endif()

  # A camera never sees the panels' markers. Needs a GPU; skips without one.
  ament_add_gtest(markers_camera_test test/markers_camera_test.cc TIMEOUT 120)
  if(TARGET markers_camera_test)
    target_compile_definitions(markers_camera_test PRIVATE
      "TEST_WORLD_DIR=\"${CMAKE_CURRENT_SOURCE_DIR}/test/worlds\"")
    target_link_libraries(markers_camera_test ${PROJECT_NAME}_core
      gz-transport::core)
    set_tests_properties(markers_camera_test PROPERTIES
      ENVIRONMENT "GZ_PARTITION=gz_maritime_gui_markers_camera_test")
  endif()

  # The panels themselves, without QML: each test builds the panels it
  # links and calls what the GUI and their QML call, behind a gz-gui
  # application on Qt's offscreen platform and in a transport partition of
  # its own, both set by the test (test/panel_test.hh).
  set(field_panels_test_panels WindPanel OceanCurrentPanel)
  set(scenario_panel_test_panels ScenarioPanel WindPanel OceanCurrentPanel)
  set(locator_pinger_panel_test_panels LocatorPingerPanel)
  foreach(test field_panels_test scenario_panel_test locator_pinger_panel_test)
    ament_add_gtest(${test} test/${test}.cc SKIP_LINKING_MAIN_LIBRARIES
      TIMEOUT 120)
    if(TARGET ${test})
      target_include_directories(${test} PRIVATE src)
      target_link_libraries(${test} ${${test}_panels} ${PROJECT_NAME}_core
        gz-sim::gui gz-gui::gz-gui gz-transport::core tinyxml2::tinyxml2)
    endif()
  endforeach()

  # Stands for MarkerManager in the offscreen GUI test, and prints what it
  # is sent.
  add_executable(marker_recorder test/marker_recorder.cc)
  target_link_libraries(marker_recorder ${PROJECT_NAME}_core
    gz-transport::core gz-msgs::core)

  # Adds a plugin late, as the plugin menu does, in the offscreen GUI test;
  # built next to the panels, on the test's GZ_GUI_PLUGIN_PATH, never
  # installed.
  qt6_wrap_cpp(MenuLoader_moc test/MenuLoader.hh)
  qt6_add_resources(MenuLoader_rcc test/MenuLoader.qrc)
  add_library(MenuLoader SHARED
    test/MenuLoader.cc ${MenuLoader_moc} ${MenuLoader_rcc})
  target_link_libraries(MenuLoader PRIVATE gz-gui::gz-gui tinyxml2::tinyxml2)

  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_gui_reads_recipes test/test_gui_reads_recipes.py
    TIMEOUT 240
    APPEND_ENV GZ_GUI_PLUGIN_PATH=${CMAKE_CURRENT_BINARY_DIR}
    ENV MARKER_RECORDER=$<TARGET_FILE:marker_recorder>)
endif()

# GZ_GUI_PLUGIN_PATH hook so gz-sim's GUI finds the plugin library.
ament_environment_hooks("hooks/hook.dsv.in")
ament_environment_hooks("hooks/hook.sh.in")

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_include_directories(include)
ament_export_dependencies(gz_sim_vendor gz_msgs_vendor gz_wind gz_ocean_current
  gz_locator_pinger)

ament_package()
