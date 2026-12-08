cmake_minimum_required(VERSION 3.20)
project(xlerobot_ui)
find_package(ament_cmake REQUIRED)
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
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
install(PROGRAMS scripts/usb_cams.py DESTINATION lib/${PROJECT_NAME})
install(
  DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)
ament_package()
