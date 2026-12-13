cmake_minimum_required(VERSION 3.20)
project(xlerobot_navigation)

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
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  # Shared lint settings: ament_flake8.ini at the repository root; pep257 with the same docstring exceptions
  find_file(XLEROBOT_FLAKE8_CONFIG ament_flake8.ini
    PATHS "${CMAKE_CURRENT_SOURCE_DIR}/.." "${CMAKE_CURRENT_SOURCE_DIR}/../.." NO_DEFAULT_PATH)
  if(XLEROBOT_FLAKE8_CONFIG)   # else ament defaults (package outside its repo): flake8 test reports it
    set(ament_cmake_flake8_CONFIG_FILE "${XLEROBOT_FLAKE8_CONFIG}")
  endif()
  list(APPEND AMENT_LINT_AUTO_EXCLUDE ament_cmake_pep257)   # run below with the exceptions
  ament_lint_auto_find_test_dependencies()
  ament_pep257(--add-ignore D205 D208 D209 D213)
endif()

install(
  DIRECTORY launch config maps
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS scripts/wheel_odometry.py scripts/dock_pose_relay.py scripts/nav_skills.py scripts/people_guard.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
