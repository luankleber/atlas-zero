cmake_minimum_required(VERSION 3.5)
project(atlas-zero)

# Default to C99
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(field_reference test/test_field_reference.py)
  ament_add_pytest_test(auto_avoidance test/test_auto_avoidance.py)
  # the following line skips the linter which checks for copyrights
  # uncomment the line when a copyright and license is not present in all source files
  #set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # uncomment the line when this package is not in a git repo
  #set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

install(
  DIRECTORY config description launch worlds models meshes maps
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS
    scripts/aruco_docking.py
    scripts/docking_dashboard.py
    scripts/motion_manager.py
    scripts/gps_localization.py
    scripts/gps_simulator.py
  DESTINATION lib/${PROJECT_NAME}
)

install(
  FILES
    scripts/chevron_down.svg
    scripts/chevron_up.svg
    scripts/manual_gamepad.py
    scripts/hud_widgets.py
    scripts/liquid_hud.qss
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
