cmake_minimum_required(VERSION 3.8)
project(bot_localization)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(rclpy REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs)

# compressed_realsense C++ node
add_executable(compressed_realsense_node
  src/compressed_realsense.cpp
  src/compressed_realsense_node.cpp
)

target_include_directories(compressed_realsense_node PUBLIC
  include
  ${OpenCV_INCLUDE_DIRS}
)

target_link_libraries(compressed_realsense_node
  ${OpenCV_LIBS}
)

ament_target_dependencies(compressed_realsense_node
  rclcpp
  rclcpp_lifecycle
  std_msgs
  sensor_msgs
)

install(TARGETS
  compressed_realsense_node
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

install(
  DIRECTORY
    launch
  DESTINATION
    share/${PROJECT_NAME}/
  PATTERN "__pycache__" EXCLUDE
)

# Helper modules imported as `from utils.<mod> import ...` by the scripts below.
install(
  DIRECTORY scripts/utils
  DESTINATION lib/${PROJECT_NAME}
  FILES_MATCHING PATTERN "*.py"
)

install(PROGRAMS
  scripts/map_odom.py
  scripts/rtab_manager.py
  DESTINATION lib/${PROJECT_NAME}
)
ament_python_install_package(${PROJECT_NAME}) # Only needed in case rosidl_generate_interfaces is not called

ament_package()
