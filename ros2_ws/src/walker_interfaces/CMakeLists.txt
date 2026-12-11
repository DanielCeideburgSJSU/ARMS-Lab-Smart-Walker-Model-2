cmake_minimum_required(VERSION 3.8)
project(walker_interfaces)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# 1. Find the message generation package
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)

set(msg_files
  "msg/HandleForces.msg"
  "msg/LocalView.msg"
  "msg/Float32MultiArrayStamped.msg"
)
# 2. Generate the interfaces
# List all your .msg files here (located in the msg/ directory)
rosidl_generate_interfaces(${PROJECT_NAME}
  ${msg_files}
  DEPENDENCIES builtin_interfaces std_msgs
)
# 3. Install the launch files
install(
  DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

# 3. Export dependencies for downstream packages
ament_export_dependencies(rosidl_default_runtime)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
