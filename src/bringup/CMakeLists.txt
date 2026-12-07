cmake_minimum_required(VERSION 3.8)
project(bringup)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY launch rviz
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS
  scripts/wait_for_nav_tf.py
  scripts/wait_for_nav_inputs.py
  scripts/teleop_keyboard
  scripts/teleop_arm
  scripts/teleop_mobile_arm
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(camera_launch test/test_camera_launch.py)
  ament_add_pytest_test(arm_launch test/test_arm_launch.py)
  ament_add_pytest_test(composition test/test_composition.py)
endif()

ament_package()
