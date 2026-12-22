cmake_minimum_required(VERSION 3.16)
project(foxibot_hardware)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 20)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(foxibot_common REQUIRED)
find_package(foxibot_math REQUIRED)
find_package(foxibot_protocol REQUIRED)

add_library(${PROJECT_NAME}
  src/lib/servo_config.cpp
  # src/lib/mock_servo_driver.cpp     # étape 3
  # src/lib/hardware_manager.cpp      # étape 4
  # src/lib/stm32_servo_bridge.cpp    # étape 6
  # src/lib/posix_serial_port.cpp     # étape 7
)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(${PROJECT_NAME} PUBLIC
  foxibot_common::foxibot_common
  foxibot_math::foxibot_math
  foxibot_protocol::foxibot_protocol)

# étape 8
# add_executable(hardware_demo demo/hardware_demo.cpp)
# target_link_libraries(hardware_demo ${PROJECT_NAME})

install(DIRECTORY include/ DESTINATION include)
install(TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

# étape 8
# install(TARGETS hardware_demo
#   DESTINATION lib/${PROJECT_NAME})

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(foxibot_common foxibot_math foxibot_protocol)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(AMENT_LINT_AUTO_EXCLUDE ament_cmake_uncrustify)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  foreach(test_name
      test_servo_config
      # test_mock_servo_driver        # étape 3
      # test_hardware_manager         # étape 4
      # test_stm32_servo_bridge       # étape 6
  )
    ament_add_gtest(${test_name} test/${test_name}.cpp)
    target_link_libraries(${test_name} ${PROJECT_NAME})
  endforeach()
endif()

ament_package()
