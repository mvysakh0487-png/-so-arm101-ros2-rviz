cmake_minimum_required(VERSION 3.8)
project(so_arm101_description)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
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

ament_package()
install(
  DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

install(
  FILES urdf/so_arm101.urdf
  DESTINATION share/${PROJECT_NAME}/urdf
)

install(
  FILES
    urdf/so101_arm.urdf.xacro
    urdf/so101_arm_common.xacro
    urdf/so101_cameras.xacro
    urdf/so101_macros.xacro
    urdf/so101_materials.xacro
  DESTINATION share/${PROJECT_NAME}/urdf
)

install(
  DIRECTORY
    urdf/end_effectors
    urdf/ros2_control
  DESTINATION share/${PROJECT_NAME}/urdf
)

install(
  DIRECTORY meshes
  DESTINATION share/${PROJECT_NAME}
)
