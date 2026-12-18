cmake_minimum_required(VERSION 3.8)
project(rm_vision_node)

# 1. C++ 标准 (17，代码要用 Lambda、make_shared)
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

# 2. 开启警告提示 (便于发现代码隐患)
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# 3. 查找依赖包
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2 REQUIRED)
find_package(OpenCV REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenVINO REQUIRED)

# 4. 生成可执行文件 (把 src 下的所有 cpp 文件一起编译)
# 注意：后续加的别的 cpp 文件，加到这里喵
add_executable(rm_vision_node
  src/main.cpp
  src/vision_node.cpp
  src/yolo_detector.cpp
  src/pnp_solver.cpp
  src/filter.cpp
)

##去哪里找头文件
##PUBLIC：权限修饰符
##${CMAKE_CURRENT_SOURCE_DIR}：代表当前 CMakeLists.txt 文件所在的那个绝对路径（也就是 rm_vision_node 文件夹）
target_include_directories(rm_vision_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)



# 5. 链接 OpenCV 库 (没有这行，cv::solvePnP 会报错)（链接，顾名思义，连接函数具体实现）
target_link_libraries(rm_vision_node ${OpenCV_LIBS}
openvino::runtime)  # 加上这行链接库

# 6. 绑定 ROS2 依赖（作用顾名思义：将某某和某某绑定，绑定头头）
ament_target_dependencies(rm_vision_node
  rclcpp
  std_msgs
  sensor_msgs
  geometry_msgs
  tf2_ros
  tf2
  cv_bridge
)

# 7. 安装规则 (让 ros2 run 和 ros2 launch 能找到你的程序)
install(TARGETS
  rm_vision_node
  DESTINATION lib/${PROJECT_NAME}
)

# 8. 安装 launch 文件夹 (供 Python 启动文件使用)
install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

# 9. 安装 config 文件夹 (供 yaml 参数文件使用)
install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

# 10. 测试配置

#if(BUILD_TESTING)
#  find_package(ament_lint_auto REQUIRED)
#  set(ament_cmake_copyright_FOUND TRUE)
#  set(ament_cmake_cpplint_FOUND TRUE)
#  ament_lint_auto_find_test_dependencies()
#endif()

ament_package()