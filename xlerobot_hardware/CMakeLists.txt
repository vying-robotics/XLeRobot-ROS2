cmake_minimum_required(VERSION 3.20)
project(xlerobot_hardware)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
set(CMAKE_CXX_STANDARD 17)

find_package(ament_cmake REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(yaml-cpp REQUIRED)

add_library(${PROJECT_NAME} SHARED
  src/feetech_bus.cpp
  src/conversions.cpp
  src/xlerobot_system.cpp
)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(${PROJECT_NAME} PUBLIC
  hardware_interface::hardware_interface
  pluginlib::pluginlib
  rclcpp::rclcpp
  rclcpp_lifecycle::rclcpp_lifecycle
  nlohmann_json::nlohmann_json
  yaml-cpp
)

pluginlib_export_plugin_description_file(hardware_interface xlerobot_hardware.xml)

install(TARGETS ${PROJECT_NAME} EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch urdf DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/twist_stamper.py scripts/twin_bridge.py DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  # Python lint (scripts, launch files)
  find_package(ament_cmake_flake8 REQUIRED)
  find_package(ament_cmake_pep257 REQUIRED)
  # Shared lint settings: ament_flake8.ini at the repository root; pep257 with the same docstring exceptions
  find_file(XLEROBOT_FLAKE8_CONFIG ament_flake8.ini
    PATHS "${CMAKE_CURRENT_SOURCE_DIR}/.." "${CMAKE_CURRENT_SOURCE_DIR}/../.." NO_DEFAULT_PATH)
  if(XLEROBOT_FLAKE8_CONFIG)   # else ament defaults (package outside its repo): flake8 test reports it
    ament_flake8(CONFIG_FILE "${XLEROBOT_FLAKE8_CONFIG}")
  else()
    ament_flake8()
  endif()
  ament_pep257(--add-ignore D205 D208 D209 D213)
  find_package(ament_cmake_gtest REQUIRED)
  set(FIXTURES ${CMAKE_CURRENT_SOURCE_DIR}/test/fixtures)
  ament_add_gtest(test_protocol test/test_protocol.cpp)
  target_link_libraries(test_protocol ${PROJECT_NAME})
  ament_add_gtest(test_conversions test/test_conversions.cpp)
  target_link_libraries(test_conversions ${PROJECT_NAME} nlohmann_json::nlohmann_json)
  target_compile_definitions(test_conversions PRIVATE FIXTURES="${FIXTURES}")
  ament_add_gtest(test_fake_bus test/test_fake_bus.cpp)
  target_link_libraries(test_fake_bus ${PROJECT_NAME} util)
  ament_add_gtest(test_system test/test_system.cpp)
  target_link_libraries(test_system ${PROJECT_NAME} util)
  target_compile_definitions(test_system PRIVATE FIXTURES="${FIXTURES}")
  # Fake buses for a controller-manager run without servos (test/cm_smoke.sh)
  add_executable(fake_feetech_buses test/fake_feetech_buses.cpp)
  target_link_libraries(fake_feetech_buses ${PROJECT_NAME} util nlohmann_json::nlohmann_json)
  target_compile_definitions(fake_feetech_buses PRIVATE FIXTURES="${FIXTURES}")
endif()

ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME})
ament_export_targets(export_${PROJECT_NAME})
ament_export_dependencies(hardware_interface pluginlib rclcpp rclcpp_lifecycle)
ament_package()
