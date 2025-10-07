cmake_minimum_required(VERSION 3.5)
project(my_hik_camera)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# --- ROS2 依赖 ---
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED) # <--- 【补充】添加 std_msgs 依赖
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED)
find_package(camera_info_manager REQUIRED)
find_package(image_transport REQUIRED)

# --- Hikvision SDK 路径 ---
# 确保这个路径指向您系统中海康 SDK 的实际位置
# 使用 ${CMAKE_CURRENT_SOURCE_DIR} 可以更准确地指向当前包的路径
set(HIK_SDK_PATH "${CMAKE_CURRENT_SOURCE_DIR}/../../HikSDK/MVS-4.6.0_x86_64_20250808")

if(NOT EXISTS "${HIK_SDK_PATH}/include/MvCameraControl.h")
  message(FATAL_ERROR "MvCameraControl.h not found at ${HIK_SDK_PATH}/include. Please check the HIK_SDK_PATH in CMakeLists.txt")
endif()

include_directories(
  include
  ${HIK_SDK_PATH}/include
  ${OpenCV_INCLUDE_DIRS}
)

link_directories(${HIK_SDK_PATH}/lib/64)

# --- 源文件 ---
add_executable(hik_camera_node src/hik_camera_node.cpp)

# --- 链接依赖 ---
ament_target_dependencies(hik_camera_node
  rclcpp
  sensor_msgs
  std_msgs # <--- 【补充】添加 std_msgs 链接
  cv_bridge
  OpenCV
  camera_info_manager
  "image_transport" 
)

target_link_libraries(hik_camera_node
  MvCameraControl
  pthread
  dl
)

# --- 安装规则 ---
# 安装可执行节点
install(TARGETS hik_camera_node
  DESTINATION lib/${PROJECT_NAME}
)

# 安装 launch 文件
install(DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
)

# 安装 config 目录下的所有文件 (包括 .yaml 和 .rviz)
install(DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config
)

# 安装 package.xml (ament_package() 会自动处理)
# 安装 README.md (好习惯)
install(FILES README.md
  DESTINATION share/${PROJECT_NAME}
)

ament_package()








































