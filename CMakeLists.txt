cmake_minimum_required(VERSION 3.8)
project(cafe_robot)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclpy REQUIRED)

# Install Python scripts as executables
install(PROGRAMS
  scripts/odom_tf_broadcaster.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME odom_tf_broadcaster
)

install(PROGRAMS
  scripts/butler_node.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME butler_node
)

install(PROGRAMS
  scripts/set_initial_pose.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME set_initial_pose
)

# Install resource directories
install(DIRECTORY launch meshes urdf worlds behavior_trees
  DESTINATION share/${PROJECT_NAME}
)

if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/config")
  install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
endif()

if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/maps")
  install(DIRECTORY maps DESTINATION share/${PROJECT_NAME})
endif()

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()