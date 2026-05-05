cmake_minimum_required(VERSION 3.8)
project(patient_calibration)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# 1. 查找依赖
find_package(ament_cmake REQUIRED)
find_package(rclpy REQUIRED)
find_package(action_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

# 2. 生成 Action 接口
rosidl_generate_interfaces(${PROJECT_NAME}
  "action/Moxibustion.action"
  DEPENDENCIES action_msgs geometry_msgs
)

# 3. 安装 Python 源码模块到 site-packages
install(
  DIRECTORY patient_calibration/
  DESTINATION local/lib/python3.10/dist-packages/${PROJECT_NAME}
  FILES_MATCHING PATTERN "*.py"
)

# 4. 安装 Launch 文件
install(
  DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
)

# 5. 安装 Python 脚本入口
install(PROGRAMS
  patient_calibration/moxibustion_action_server.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME moxibustion_server
)
install(PROGRAMS
  patient_calibration/path_teaching_node.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME path_teaching
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

# 5. 声明包
ament_package()