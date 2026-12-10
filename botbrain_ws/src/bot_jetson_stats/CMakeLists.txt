cmake_minimum_required(VERSION 3.8)
project(bot_jetson_stats)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclpy REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)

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

install(PROGRAMS
  scripts/diagnostic_stats_terminal_viewer.py
  scripts/ros2_jtop_node.py
  scripts/wifi_services.py
  DESTINATION lib/${PROJECT_NAME}
)

# Install helper modules used by scripts (imported via sys.path-augmented
# `from utils.* import ...`). Must land alongside the scripts in lib/.
install(
  DIRECTORY
    scripts/utils
  DESTINATION
    lib/${PROJECT_NAME}
  FILES_MATCHING PATTERN "*.py"
)

ament_python_install_package(${PROJECT_NAME})


ament_package()
