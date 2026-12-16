import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    # 1. 定位你的 params.yaml 配置文件
    # 这里会自动找到安装目录下的 share/rm_vision_node/config/params.yaml
    config_file = os.path.join(
        get_package_share_directory('rm_vision_node'),
        'config',
        'params.yaml'
    )

    # 2. 定义你的 C++ 节点
    vision_node = Node(
        package='rm_vision_node',      # 你的包名
        executable='rm_vision_node',   # 你的 C++ 编译出来的可执行文件名 (CMakeLists里的 add_executable 名字)
        name='rm_vision_node',         # 节点在 ROS2 系统里的名字
        output='screen',               # 让节点的打印信息直接输出到终端屏幕上
        parameters=[config_file]       # 加载刚才找到的 yaml 配置文件
    )

    # 3. 把这些节点打包返回
    return LaunchDescription([
        vision_node
    ])