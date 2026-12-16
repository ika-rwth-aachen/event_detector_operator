cmake_minimum_required(VERSION 3.8)
project(event_detector_operator_plugin)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(application_manager_interfaces REQUIRED)
find_package(etsi_its_cam_msgs REQUIRED)
find_package(etsi_its_msgs_utils REQUIRED)
find_package(event_detector REQUIRED)
find_package(perception_msgs REQUIRED)
find_package(perception_msgs_utils REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)

set(TARGET_NAME event_detector_operator_plugin)

add_library(${TARGET_NAME} SHARED
  src/EdgeDeploymentRule.cpp
  src/OperatorRule.cpp
  src/rules/collective_perception/CollectivePerceptionRule.cpp
  src/rules/cooperative_perception_planning/CooperativePerceptionPlanningRule.cpp
  src/rules/cooperative_trajectory_planning/CooperativeTrajectoryPlanningRule.cpp
  src/rules/pose_point_cloud_db_recording/PosePointCloudDbRecordingRule.cpp
  src/rules/rita_perception_on_demand/RitaPerceptionOnDemandRule.cpp
  src/rules/rita_recording_trigger/RitaRecordingTriggerRule.cpp
  src/rules/template/TemplateRule.cpp
)

pluginlib_export_plugin_description_file(event_detector plugins.xml)

target_include_directories(${TARGET_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_compile_features(${TARGET_NAME} PUBLIC c_std_99 cxx_std_17)

ament_target_dependencies(${TARGET_NAME}
  application_manager_interfaces
  etsi_its_cam_msgs
  etsi_its_msgs_utils
  event_detector
  perception_msgs
  perception_msgs_utils
  pluginlib
  rclcpp
)

install(TARGETS ${TARGET_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
  OPTIONAL
)

install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
  OPTIONAL
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_clang_format_CONFIG_FILE ${CMAKE_CURRENT_SOURCE_DIR}/../.vscode/format/.clang-format)
  set(ament_cmake_clang_tidy_CONFIG_FILE ${CMAKE_CURRENT_SOURCE_DIR}/../.vscode/lint/.clang-tidy)
  set(ament_cmake_flake8_CONFIG_FILE ${CMAKE_CURRENT_SOURCE_DIR}/../.vscode/lint/ament_flake8.ini)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
