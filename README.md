# RoboMaster 视觉考核 - YOLO 识别与 PnP 解算

## 运行环境
- Ubuntu 22.04 + ROS2 Humble
- OpenCV 4.x + OpenVINO 2023
- Foxglove Studio

## 核心功能
- [x] YOLOv5 OpenVINO C++ 推理（输出 22 列张量，含 Sigmoid 激活）
- [x] PnP 解算与重投影验证（误差稳定在 0.1px 级别）
- [x] TF 坐标树发布（base_link -> camera_link -> camera_optical_frame）
- [x] ROS2 动态参数实时调整（conf_threshold）

## 编译与运行
```bash
colcon build --packages-select rm_vision_node
source install/setup.bash
ros2 run rm_vision_node rm_vision_node

##启动节点
```bash
cd ~/dev_ ws
source install/setup.bash
ros2 run rm_vision_node rm_vision_node

##启动foxglove桥接
```bash
source /opt/ros/humble/setup.bash
ros2 launch foxglove_bridge foxglove_bridge_launch.xml

##启动foxglove(强制使用 X11 窗口系统，不用 Wayland;指定 Chromium 的图形抽象层为 ANGLE;让 ANGLE 使用 SwiftShader 作为渲染后端,swiftshader是纯cpu渲染器；关闭 Chromium 的 GPU 沙箱隔离)
```bash
foxglove-studio --ozone-platform=x11 --use-gl=angle --use-angle=swiftshader --disable-gpu-sandbox

##调参
```bash
source ~/dev_ws/install/setup.bash
ros2 param set /rm_vision conf_threshold xx