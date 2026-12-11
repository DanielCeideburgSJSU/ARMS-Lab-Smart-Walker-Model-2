cmake_minimum_required(VERSION 3.8)
project(path_planning)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(walker_interfaces REQUIRED)
find_package(Qt5 REQUIRED COMPONENTS Widgets)

# NOTE: the Python implementations in path_planning/ (UI.py,
# path_generation.py, dstar_lite.py) are legacy prototypes superseded by the
# C++ nodes below and are intentionally NOT installed, so the wrong node
# cannot be launched by accident.

include_directories(include)

add_executable(path_generation_node
  src/path_generation.cpp
  src/dstar_lite.cpp
)

ament_target_dependencies(path_generation_node
  rclcpp
  nav_msgs
  std_msgs
  tf2
  tf2_ros
  geometry_msgs
  walker_interfaces
)

add_executable(ui_node src/ui_node.cpp)
target_compile_features(ui_node PUBLIC cxx_std_17)
ament_target_dependencies(ui_node
  rclcpp std_msgs tf2 tf2_ros geometry_msgs walker_interfaces)
target_link_libraries(ui_node Qt5::Widgets)

install(TARGETS
  path_generation_node
  ui_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include/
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

ament_package()
