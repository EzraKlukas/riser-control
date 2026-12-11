cmake_minimum_required(VERSION 3.8)
project(riser_inverted_pendulum)
find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(controller_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(std_srvs REQUIRED)

add_library(inverted_pendulum_controller SHARED src/inverted_pendulum_controller.cpp)
target_include_directories(inverted_pendulum_controller PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
set_target_properties(inverted_pendulum_controller PROPERTIES
  CXX_STANDARD 17 CXX_STANDARD_REQUIRED YES CXX_EXTENSIONS NO)
ament_target_dependencies(inverted_pendulum_controller
  ament_index_cpp controller_interface hardware_interface pluginlib rclcpp rclcpp_lifecycle std_srvs)
pluginlib_export_plugin_description_file(controller_interface plugins.xml)
install(TARGETS inverted_pendulum_controller LIBRARY DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

include(CTest)
if(BUILD_TESTING)
  add_executable(mode_test test/mode_test.cpp)
  target_compile_features(mode_test PRIVATE cxx_std_17)
  target_link_libraries(mode_test inverted_pendulum_controller)
  ament_target_dependencies(mode_test controller_interface hardware_interface rclcpp rclcpp_lifecycle)
  add_test(NAME balance_mode COMMAND mode_test)
  add_executable(pendulum_rate_test test/pendulum_rate_test.cpp)
  target_include_directories(pendulum_rate_test PRIVATE include)
  target_compile_features(pendulum_rate_test PRIVATE cxx_std_17)
  add_test(NAME pendulum_rate COMMAND pendulum_rate_test)
endif()

ament_package()
