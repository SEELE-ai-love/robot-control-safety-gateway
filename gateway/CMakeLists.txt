cmake_minimum_required(VERSION 3.8)
project(gateway)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(px4_msgs REQUIRED)
find_package(std_srvs REQUIRED)

add_executable(gateway_node src/gateway_node.cpp)
target_compile_features(gateway_node PRIVATE cxx_std_17)
ament_target_dependencies(gateway_node rclcpp geometry_msgs px4_msgs)

add_executable(gateway_cmd_whitelist src/gateway_cmd_whitelist.cpp)
target_compile_features(gateway_cmd_whitelist PRIVATE cxx_std_17)
target_include_directories(gateway_cmd_whitelist PRIVATE include)
ament_target_dependencies(gateway_cmd_whitelist rclcpp geometry_msgs px4_msgs std_srvs)

install(TARGETS gateway_node gateway_cmd_whitelist DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_gateway_fsm test/test_gateway_fsm.cpp)
  if(TARGET test_gateway_fsm)
    target_compile_features(test_gateway_fsm PRIVATE cxx_std_17)
    target_include_directories(test_gateway_fsm PRIVATE include)
  endif()
endif()

ament_package()
