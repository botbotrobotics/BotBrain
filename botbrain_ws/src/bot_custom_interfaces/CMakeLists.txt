cmake_minimum_required(VERSION 3.8)
project(bot_custom_interfaces)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(std_msgs REQUIRED)
find_package(action_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)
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
  ament_lint_auto_find_test_dependencies()
endif()

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/RobotStatus.msg"
  "msg/Status.msg"
  "msg/StatusArray.msg"
  "srv/Mode.srv"
  "srv/Pose.srv"
  "srv/ContinuousGait.srv"
  "srv/Euler.srv"
  "srv/SpeedLevel.srv"
  "srv/CurrentMode.srv"
  "srv/LightControl.srv"
  "srv/ObstacleAvoidance.srv"
  "srv/StateMachine.srv"
  "srv/yolo_srv/SetYoloFilter.srv"
  "srv/jetson_stats_srv/Fan.srv"
  "srv/jetson_stats_srv/JetsonClocks.srv"
  "srv/jetson_stats_srv/NVPModel.srv"
  "srv/jetson_stats_srv/GetAvailableNetworks.srv"
  "srv/jetson_stats_srv/ConnectWifi.srv"
  "srv/jetson_stats_srv/ForgetNetwork.srv"
  "srv/localization_srv/SetLocalization.srv"
  "srv/localization_srv/SetMapping.srv"
  "srv/localization_srv/LoadDB.srv"
  "srv/localization_srv/SaveDatabase.srv"
  "srv/localization_srv/ListDbFiles.srv"
  "srv/localization_srv/DeleteDB.srv"
  "srv/localization_srv/SetDefaultMap.srv"
  "srv/localization_srv/AnalyzeMap.srv"
  "msg/MotorTemperature.msg"
  DEPENDENCIES std_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
