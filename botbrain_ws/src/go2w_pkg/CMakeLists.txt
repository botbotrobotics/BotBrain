cmake_minimum_required(VERSION 3.8)
project(go2w_pkg)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(unitree_sdk2 REQUIRED)
find_package(bot_custom_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2_ros REQUIRED)

find_library(UNITREE_SDK2 NAMES unitree_sdk2 PATHS /usr/local/lib)
find_library(DDSCXX NAMES ddscxx PATHS /usr/local/lib)
find_library(DDSC NAMES ddsc PATHS /usr/local/lib)

include_directories(
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${CMAKE_CURRENT_SOURCE_DIR}/include/driver
    /usr/local/include/ddscxx
)

# ── C++ executables ──

add_executable(robot_node
    src/robot_node.cpp
    src/robot.cpp
    src/driver/go2_driver.cpp
)
ament_target_dependencies(robot_node
    rclcpp
    rclcpp_lifecycle
    geometry_msgs
    nav_msgs
    sensor_msgs
    std_msgs
    std_srvs
    tf2_ros
    bot_custom_interfaces
)
target_link_libraries(robot_node
    ${UNITREE_SDK2}
    ${DDSCXX}
    ${DDSC}
    pthread
)

install(TARGETS robot_node
    DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

install(
  DIRECTORY
    config
    urdf
    meshes
    xacro
    launch
    maps
  DESTINATION
    share/${PROJECT_NAME}/
  PATTERN "__pycache__" EXCLUDE
)

ament_package()
