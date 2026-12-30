cmake_minimum_required(VERSION 3.16)
project(kai_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY
  config
  launch
  DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/instantiate_vehicle.py scripts/mount_accessories.py
  scripts/sensor_transport.py
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_instantiate_vehicle test/test_instantiate_vehicle.py
    TIMEOUT 120)
  ament_add_pytest_test(test_mount_accessories test/test_mount_accessories.py
    TIMEOUT 120)
  ament_add_pytest_test(test_sensor_transport test/test_sensor_transport.py
    TIMEOUT 60)
  # The camera effects through gz_sensors_rosidl_buffer; skips itself without it.
  ament_add_pytest_test(test_effects_through_plugin test/test_effects_through_plugin.py
    TIMEOUT 600)
  # Generating the instances needs the vehicle packages; those tests skip
  # themselves without them.
  ament_add_pytest_test(test_robotx_2026 test/test_robotx_2026.py
    TIMEOUT 120)
  # The demo needs the vehicle packages; the module skips itself without them.
  # NOCAPTURE so the launch output printed at teardown reaches the test logs.
  ament_add_pytest_test(test_multi_vehicle_demo test/test_multi_vehicle_demo.py
    TIMEOUT 420 NOCAPTURE)
  ament_add_pytest_test(test_robotx_2026_launch test/test_robotx_2026_launch.py
    TIMEOUT 420 NOCAPTURE)
endif()

ament_package()
