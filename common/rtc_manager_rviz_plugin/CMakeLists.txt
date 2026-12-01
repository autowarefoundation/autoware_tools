cmake_minimum_required(VERSION 3.14)
project(rtc_manager_rviz_plugin)

find_package(autoware_cmake REQUIRED)
autoware_package()

# Use the Qt version of rviz_common. RViz cannot load a plugin built with another Qt version.
if(Qt6_FOUND)
  set(QT_VERSION_MAJOR 6)
else()
  set(QT_VERSION_MAJOR 5)
endif()
find_package(Qt${QT_VERSION_MAJOR} REQUIRED COMPONENTS Core Widgets)
find_package(fmt REQUIRED)
set(QT_LIBRARIES Qt${QT_VERSION_MAJOR}::Widgets)
set(CMAKE_AUTOMOC ON)
set(CMAKE_INCLUDE_CURRENT_DIR ON)
add_definitions(-DQT_NO_KEYWORDS)

ament_auto_add_library(${PROJECT_NAME} SHARED
  src/rtc_utils.cpp
  src/rtc_auto_mode_item.cpp
  src/rtc_auto_mode_table.cpp
  src/rtc_status_table_widget.cpp
  src/rtc_command_button.cpp
  src/rtc_manager_panel.cpp
)

target_compile_definitions(${PROJECT_NAME} PRIVATE -DRTC_MIN_START_DISTANCE=-2.0)

target_link_libraries(${PROJECT_NAME}
  ${QT_LIBRARIES}
  fmt::fmt
)

# Export the plugin to be imported by rviz2
pluginlib_export_plugin_description_file(rviz_common plugins/plugin_description.xml)

ament_auto_package(
  INSTALL_TO_SHARE
  icons
  plugins
)
