#pragma once

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <sensor_msgs/msg/image.hpp>
#include <cv_bridge/cv_bridge.h>
#include <memory>

#include "rm_vision_node/yolo_detector.hpp"
#include "rm_vision_node/pnp_solver.hpp"
#include "rm_vision_node/filter.hpp"

//继承父类
class RMVisionNode : public rclcpp::Node {
public:
    RMVisionNode();

private:
    cv::VideoCapture cap_;
    
    //比较核心的私有函数
    void process_frame();
    void publish_tf(const cv::Mat& rvec, const cv::Mat& tvec);
    void publish_image(const cv::Mat& frame);
    void publish_static_tf();

    //聚合算法模块!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!
    std::unique_ptr<YoloDetector> yolo_;
    std::unique_ptr<PnpSolver> pnp_;
    std::unique_ptr<MovingAverageFilter> filter_;

    //通讯组件
    rclcpp::TimerBase::SharedPtr timer_;
    std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
    std::shared_ptr<tf2_ros::StaticTransformBroadcaster> static_tf_broadcaster_;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr image_pub_;
};