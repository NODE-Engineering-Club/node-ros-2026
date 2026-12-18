cmake_minimum_required(VERSION 3.8)
project(omniscan_bridge)

# A mixed package. The node is C++. The Python `omniscan_bridge.core` is still
# installed alongside it, because mission_recorder, asket_sim, gui_backend and
# system_test import it; it goes when they no longer do. See README.md.

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(asket_interfaces REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(yaml_cpp_vendor REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(Threads REQUIRED)

# yaml-cpp 0.8 exports a namespaced target; 0.7 and earlier only the bare one.
if(TARGET yaml-cpp::yaml-cpp)
  set(YAML_CPP_TARGET yaml-cpp::yaml-cpp)
else()
  set(YAML_CPP_TARGET yaml-cpp)
endif()

# -- core: everything with no ROS in it --------------------------------------
#
# The repository's one structural rule, in C++: the parser, the geometry, the
# health maths and the mounting loader never include rclcpp, so they are
# tested without ROS, a socket or a sonar.

add_library(omniscan_bridge_core STATIC
  src/core/geometry.cpp
  src/core/mounting.cpp
  src/core/parser.cpp
  src/core/ping_protocol.cpp
  src/core/status.cpp
  src/core/transport.cpp
)
target_include_directories(omniscan_bridge_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
target_link_libraries(omniscan_bridge_core PUBLIC ${YAML_CPP_TARGET} Threads::Threads)
set_target_properties(omniscan_bridge_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

# -- the node ------------------------------------------------------------------
#
# Same executable name as the Python node it replaces, so asket.launch.py and
# gui.launch.py start it unchanged.

add_executable(omniscan_bridge_node src/omniscan_bridge_node.cpp)
target_link_libraries(omniscan_bridge_node omniscan_bridge_core)
ament_target_dependencies(omniscan_bridge_node
  rclcpp
  asket_interfaces
  diagnostic_msgs
  sensor_msgs
  std_msgs
  std_srvs
)

install(TARGETS omniscan_bridge_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

# The Python package: `omniscan_bridge/` with its `core/`.
ament_python_install_package(${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_omniscan_bridge_core
    test/cpp/test_end_to_end.cpp
    test/cpp/test_geometry.cpp
    test/cpp/test_mounting.cpp
    test/cpp/test_parser.cpp
    test/cpp/test_ping_protocol.cpp
    test/cpp/test_status.cpp
    test/cpp/test_transport.cpp
  )
  target_link_libraries(test_omniscan_bridge_core omniscan_bridge_core)
  # For the test that reads the mounting.yaml this package ships.
  target_compile_definitions(test_omniscan_bridge_core PRIVATE
    OMNISCAN_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}"
  )
endif()

ament_package()
