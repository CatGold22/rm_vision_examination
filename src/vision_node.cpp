
#include "rm_vision_node/vision_node.hpp"
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>

//初始化列表（冒号后面的部分）直接调用父类 rclcpp::Node 的构造函数，给节点起名叫 "rm_vision_node"
RMVisionNode::RMVisionNode() : Node("rm_vision_node") {
    // 1. 参数声明
    this->declare_parameter("conf_threshold", 0.8);//（置信度阈值），默认值是 0.8

    // 2. 初始化模块
    yolo_ = std::make_unique<YoloDetector>();
    // 写了绝对路径，或许也可以改成相对路径，比如 "./data/0526.xml",不知道。
    yolo_->loadModel("/home/catgold/dev_ws/data/0526.xml", 0.8);

    //double 类型的矩阵，
    // 缩放后的真实内参 (对应 1240x1624 的视频)
    cv::Mat K = (cv::Mat_<double>(3, 3) << 
        3075.19, 0.0, 588.66, 
        0.0, 5365.86, 850.38, 
        0.0, 0.0, 1.0);
        
    // 填入 6mm 镜头的真实畸变系数
    cv::Mat D = (cv::Mat_<double>(5, 1) << 
        -0.029757126887136703, 
        0.371503828585697, 
        0.0011898367108863406, 
        -0.0025516396408119418, 
        0.0);

    // 使用小装甲板的真实尺寸：宽 0.135m，高 0.055m
    pnp_ = std::make_unique<PnpSolver>(K, D, 0.135, 0.055); 

    filter_ = std::make_unique<MovingAverageFilter>(5);//在filter.hpp里，窗口大小是5，代表平均最近5帧的平移向量tvec

    // 3. 初始化广播器和发布者
    tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);//目标变量 = std::make_shared<类名>(构造函数参数);
    static_tf_broadcaster_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(this);
    image_pub_ = this->create_publisher<sensor_msgs::msg::Image>("debug_image", 10);//目标变量 = 对象指针->模板函数<模板类型>(参数1, 参数2);//频道名字与消息队列长度，让ros2找到话题

    //打开视频文件，判断是否成功打开
    cap_.open("/home/catgold/dev_ws/data/original_video.mp4");
    if (!cap_.isOpened()) {
        RCLCPP_ERROR(this->get_logger(), "视频打开失败！请检查 data/original_video.mp4 路径");
    }

    // 4. 发布静态外参
    publish_static_tf();

    // 5. 启动定时器
    timer_ = this->create_wall_timer(
        std::chrono::milliseconds(100),//读取时间
        std::bind(&RMVisionNode::process_frame, this)//
    );
    
    RCLCPP_INFO(this->get_logger(), "视觉节点已启动，正在处理视频...");
}

void RMVisionNode::publish_static_tf() {
    // --- TF 1: base_link -> camera_link (云台安装外参) ---
    geometry_msgs::msg::TransformStamped t1;
    t1.header.stamp = this->get_clock()->now();//获取当前时间戳
    t1.header.frame_id = "base_link";
    t1.child_frame_id = "camera_link";
    
    // README 第 2.2 节给的平移
    t1.transform.translation.x = 0.0461892;
    t1.transform.translation.y = 0.0;
    t1.transform.translation.z = -0.0603874;
    
    // README 给的旋转 rpy = [0.0, 0.091, 0.0] (Pitch 转角)
    // 大肥鱼算好的四元数：x=0, y=0.04548, z=0, w=0.99896
    t1.transform.rotation.x = 0.0;
    t1.transform.rotation.y = 0.04548;
    t1.transform.rotation.z = 0.0;
    t1.transform.rotation.w = 0.99896;
    static_tf_broadcaster_->sendTransform(t1);//通过静态广播器把消息发出去。

    // --- TF 2: camera_link -> camera_optical_frame (光学坐标系固定旋转)
    geometry_msgs::msg::TransformStamped t2;
    t2.header.stamp = this->get_clock()->now();//获取当前时间戳
    t2.header.frame_id = "camera_link";
    t2.child_frame_id = "camera_optical_frame";
    
    // 平移为0
    t2.transform.translation.x = 0.0;
    t2.transform.translation.y = 0.0;
    t2.transform.translation.z = 0.0;
    
    // README 给的旋转 rpy = [-π/2, 0, -π/2]
    // 大飞鱼算好的四元数：x=-0.5, y=0.5, z=-0.5, w=0.5
    t2.transform.rotation.x = -0.5;
    t2.transform.rotation.y = 0.5;
    t2.transform.rotation.z = -0.5;
    t2.transform.rotation.w = 0.5;
    static_tf_broadcaster_->sendTransform(t2);
}

void RMVisionNode::process_frame() {
    // 1. 【修改4】从视频读取真实帧
    cv::Mat frame;
    cap_ >> frame;
    if (frame.empty()) {
        cap_.set(cv::CAP_PROP_POS_FRAMES, 0); // 读到结尾自动重头开始
        return;
    }

    // 2. 动态调参
    double current_conf = this->get_parameter("conf_threshold").as_double();//把当前 conf_threshold 的值读出来，转成 double
    yolo_->setConfidenceThreshold(current_conf);//请看 yolo_detector.hpp 的 setConfidenceThreshold 函数（26行），里面会把 conf_threshold_ 改成新的值！！！！！！！！！！！！！！！

    // 3. YOLO 检测
    YoloResult yolo_res = yolo_->detect(frame);
    if (!yolo_res.detected) {
        // 没检测到，只发画面，不发坐标！！！！！！！！！！！！！！！！！！！！！！！！！！！！！！！1
        publish_image(frame);
        return; 
    }

    // 4. PnP 解算
    PnPResult pnp_res = pnp_->solve(yolo_res.points);
    if (!pnp_res.success) return;

    // 5. 滤波处理
    cv::Mat filtered_tvec = filter_->update(pnp_res.tvec);

    // 6. 发布 TF
    publish_tf(pnp_res.rvec, filtered_tvec);

    // 7. 画框并发布图像
    for (int i = 0; i < 4; i++) {
        cv::line(frame, yolo_res.points[i], yolo_res.points[(i + 1) % 4], cv::Scalar(180, 105, 255), 2);//cv::line(图像, 起点, 终点, 颜色(BGR), 线宽)
    }
    //把重投影误差（0.11px）用红字写在画面的左上角。
    cv::putText(frame, "Err: " + std::to_string(pnp_res.reproj_error), cv::Point(20, 40), cv::FONT_HERSHEY_SIMPLEX, 1, cv::Scalar(180, 105, 255), 2);//cv::putText(图像, 文本, 坐标, 字体, 字号, 颜色(BGR), 线宽)
    publish_image(frame);
}

void RMVisionNode::publish_tf(const cv::Mat& rvec, const cv::Mat& tvec) {
    geometry_msgs::msg::TransformStamped t;
    t.header.stamp = this->get_clock()->now();//获取当前时间戳
    t.header.frame_id = "camera_optical_frame";
    t.child_frame_id = "target_armor";

    // OpenVINO的PnP算出来通常是m，不需要除以1000
    t.transform.translation.x = tvec.at<double>(0, 0);
    t.transform.translation.y = tvec.at<double>(1, 0);
    t.transform.translation.z = tvec.at<double>(2, 0);

    // 旋转
    cv::Mat rot_matrix;
    cv::Rodrigues(rvec, rot_matrix);
    cv::Mat rot_matrix_t = rot_matrix.t(); 
    
    tf2::Matrix3x3 tf2_rot(
        rot_matrix_t.at<double>(0, 0), rot_matrix_t.at<double>(0, 1), rot_matrix_t.at<double>(0, 2),
        rot_matrix_t.at<double>(1, 0), rot_matrix_t.at<double>(1, 1), rot_matrix_t.at<double>(1, 2),
        rot_matrix_t.at<double>(2, 0), rot_matrix_t.at<double>(2, 1), rot_matrix_t.at<double>(2, 2)
    );
    tf2::Quaternion q;
    tf2_rot.getRotation(q);

    t.transform.rotation.x = q.x();
    t.transform.rotation.y = q.y();
    t.transform.rotation.z = q.z();
    t.transform.rotation.w = q.w();

    tf_broadcaster_->sendTransform(t);
}

void RMVisionNode::publish_image(const cv::Mat& frame) {
    std_msgs::msg::Header header;
    header.stamp = this->get_clock()->now();
    auto msg = cv_bridge::CvImage(header, "bgr8", frame).toImageMsg();
    image_pub_->publish(*msg);
}