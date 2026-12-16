#include "rm_vision_node/vision_node.hpp"

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<RMVisionNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}