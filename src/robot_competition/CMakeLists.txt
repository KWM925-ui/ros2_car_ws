cmake_minimum_required(VERSION 3.8)
project(robot_competition)

# 设置C++标准
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# -------------------- 依赖查找 --------------------
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(camera_info_manager REQUIRED)

# -------------- 新版本的 libserial --------------
find_path(SERIAL_INCLUDE_DIR
  NAMES SerialPort.h
  PATHS /usr/local/src/libserial/src/libserial
  REQUIRED
)
find_library(SERIAL_LIBRARY
  NAMES libserial.so
  PATHS /usr/local/lib
  REQUIRED
)
if(NOT SERIAL_INCLUDE_DIR OR NOT SERIAL_LIBRARY)
  message(FATAL_ERROR "libserial-dev not found")
endif()
message(STATUS "Found libserial-dev:")
message("  include: ${SERIAL_INCLUDE_DIR}")
message("  library: ${SERIAL_LIBRARY}")

# --------------- ZBar / ZXing  ---------------
find_package(PkgConfig REQUIRED)
pkg_check_modules(ZBAR QUIET zbar)
if(ZBAR_FOUND)
  message(STATUS "Found ZBar: ${ZBAR_LIBRARIES}")
else()
  find_library(ZBAR_LIBRARIES NAMES zbar PATHS /usr/lib /usr/local/lib)
  find_path(ZBAR_INCLUDE_DIRS NAMES zbar.h PATHS /usr/include /usr/local/include)
  if(ZBAR_LIBRARIES AND ZBAR_INCLUDE_DIRS)
    message(STATUS "Found ZBar manually: ${ZBAR_LIBRARIES}")
  else()
    message(WARNING "ZBar not found, QR code detection may not work")
  endif()
endif()

pkg_check_modules(ZXING QUIET ZXing)
if(ZXING_FOUND)
  message(STATUS "Found ZXing: ${ZXING_LIBRARIES}")
else()
  find_library(ZXING_LIBRARIES NAMES ZXing PATHS /usr/lib /usr/local/lib)
  find_path(ZXING_INCLUDE_DIRS NAMES ZXing/BitMatrix.h PATHS /usr/include /usr/local/include)
  if(ZXING_LIBRARIES AND ZXING_INCLUDE_DIRS)
    message(STATUS "Found ZXing manually: ${ZXING_LIBRARIES}")
  else()
    message(WARNING "ZXing not found, consider installing libzxing-dev")
  endif()
endif()
# -----------------------------------------------------

# 1. 键盘控制节点
add_executable(keyboard_control src/keyboard_control.cpp)
target_include_directories(keyboard_control PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
ament_target_dependencies(keyboard_control 
  rclcpp 
  geometry_msgs
)
install(TARGETS keyboard_control
  DESTINATION lib/${PROJECT_NAME}
)

# 2. IMU数据获取节点
add_executable(get_imu_data src/Get_imu_data.cpp)
target_include_directories(get_imu_data PRIVATE 
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${SERIAL_INCLUDE_DIR} # 添加串口库头文件路径
  /opt/ros/humble/include/tf2
  /opt/ros/humble/include/tf2_ros # 添加tf2_ros头文件路径
  /opt/ros/humble/include/tf2_msgs # 添加tf2_geometry_msgs头文件路径
)
ament_target_dependencies(get_imu_data 
  rclcpp 
  sensor_msgs 
  nav_msgs 
  geometry_msgs
  std_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  tf2_msgs
)
target_link_libraries(get_imu_data ${SERIAL_LIBRARY}) # 链接串口库

install(TARGETS get_imu_data
  DESTINATION lib/${PROJECT_NAME}
)

# 3. 二维码识别节点
add_executable(qr_code_get src/qr_code_get.cpp)
target_include_directories(qr_code_get PRIVATE 
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${ZBAR_INCLUDE_DIRS}
  ${ZXING_INCLUDE_DIRS}
)
ament_target_dependencies(qr_code_get 
  rclcpp 
  sensor_msgs 
  cv_bridge
  std_msgs
)
target_link_libraries(qr_code_get 
  ${OpenCV_LIBS} 
  ${ZBAR_LIBRARIES}
  ${ZXING_LIBRARIES}
)
install(TARGETS qr_code_get
  DESTINATION lib/${PROJECT_NAME}
)

# 4. 颜色识别节点
add_executable(see_color src/see_color.cpp)
target_include_directories(see_color PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
ament_target_dependencies(see_color 
  rclcpp 
  sensor_msgs 
  cv_bridge
  std_msgs
)
target_link_libraries(see_color ${OpenCV_LIBS})
install(TARGETS see_color
  DESTINATION lib/${PROJECT_NAME}
)

# 5. 色环检测节点
add_executable(color_circle src/color_circle.cpp)
target_include_directories(color_circle PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
ament_target_dependencies(color_circle 
  rclcpp 
  sensor_msgs 
  cv_bridge
  std_msgs
  geometry_msgs
)
target_link_libraries(color_circle ${OpenCV_LIBS})
install(TARGETS color_circle
  DESTINATION lib/${PROJECT_NAME}
)

# 6. 状态机节点
add_executable(states_steps src/states_steps.cpp)
target_include_directories(states_steps PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
ament_target_dependencies(states_steps 
  rclcpp 
  geometry_msgs 
  nav_msgs
  std_msgs
  tf2_ros
  tf2_geometry_msgs
  sensor_msgs
  tf2
)
install(TARGETS states_steps
  DESTINATION lib/${PROJECT_NAME}
)

# 7. 机械臂控制节点
add_executable(arm_control src/arm_control.cpp)
target_include_directories(arm_control PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
ament_target_dependencies(arm_control 
  rclcpp 
  geometry_msgs
  std_msgs
)
target_link_libraries(arm_control ${SERIAL_LIBRARY}) # 链接串口库
install(TARGETS arm_control
  DESTINATION lib/${PROJECT_NAME}
)

# 8. 相机驱动节点
add_executable(camera_driver src/camera_driver.cpp)
target_include_directories(camera_driver PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
ament_target_dependencies(camera_driver 
  rclcpp 
  sensor_msgs 
  cv_bridge
  camera_info_manager
)
target_link_libraries(camera_driver ${OpenCV_LIBS})
install(TARGETS camera_driver
  DESTINATION lib/${PROJECT_NAME}
)

# 9. 驱动节点 (qudon.cpp)
add_executable(qudon src/qudon.cpp)
target_include_directories(qudon PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
ament_target_dependencies(qudon 
  rclcpp 
  geometry_msgs
  sensor_msgs
  nav_msgs
  tf2
  tf2_ros
)
target_link_libraries(qudon ${SERIAL_LIBRARY}) # 链接串口库，只要用到了就链接，一定不要忘记
install(TARGETS qudon
  DESTINATION lib/${PROJECT_NAME}
)

# 安装launch文件
install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

# 安装配置文件
install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

# 导出包含目录
ament_export_include_directories(include)

# 导出依赖
ament_export_dependencies(
  rclcpp
  geometry_msgs
  sensor_msgs
  std_msgs
  cv_bridge
  tf2
  tf2_ros
  nav_msgs
  tf2_geometry_msgs
)

ament_package()