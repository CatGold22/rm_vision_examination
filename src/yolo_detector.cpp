
#include "rm_vision_node/yolo_detector.hpp"
#include <iostream>
#include <cstring>

YoloDetector::YoloDetector() {}

//try和catch是用来检查是否异常的
bool YoloDetector::loadModel(const std::string& model_path, float conf_threshold) {
    try {
        auto model = core_.read_model(model_path);//看yaml,auto自动类型推倒std::share_ptr ov::Model
        compiled_model_ = core_.compile_model(model, "CPU");//compile编译，core_.compile_model(model, "CPU")：把网络编译成 Intel CPU 专属机器码
        infer_request_ = compiled_model_.create_infer_request();//创建推理请求对象
        conf_threshold_ = conf_threshold;
        return true;
    }
    // 捕获异常，打印错误信息(不用他就会把错误一直往上抛，导致程序崩溃)，然后返回 false
    // std::exception 是所有标准异常的父类。
    //e是在异常被抛出的那一瞬间，由C++运行时系统自动生成并传出来的。
    //e.what() 是 std::exception 提供的虚函数，返回一个 const char*
    catch (const std::exception& e) {
        std::cerr << "加载 OpenVINO 模型失败: " << e.what() << std::endl;
        return false;
    }
}

void YoloDetector::setConfidenceThreshold(float new_thres) {
    conf_threshold_ = new_thres;//！！！！！！！！！！！！！！！！！！！！！！！！！！！！！！！！！！！！！！！
}

YoloResult YoloDetector::detect(cv::Mat& frame) {
    YoloResult result;
    if (frame.empty()) return result;

    // 1. 预处理：直接 resize 到 640x640，并转 RGB
    cv::Mat resized_img;
    cv::resize(frame, resized_img, cv::Size(640, 640));
    cv::cvtColor(resized_img, resized_img, cv::COLOR_BGR2RGB);
    
    // 2. 用 OpenCV 的 blobFromImage 将 NHWC（四维张量不同写法）转成 NCHW，并归一化
    //[Batch, Height, Width, Channel]
    cv::Mat blob;//装浮点数组，NCHW（四维张量不同写法）
    cv::dnn::blobFromImage(resized_img, blob, 1.0 / 255.0, cv::Size(640, 640), cv::Scalar(), false, false);//像素从0-255归化到0-1

    // 3. 构造 OpenVINO 张量 (1, 3, 640, 640)
    ov::Shape input_shape = {1, 3, 640, 640}; //张量长什么样子
    ov::Tensor input_tensor(ov::element::f16, input_shape);//装数据
    
    // 4. 手动完成 f32 到 f16 的类型转换 (解决 ParameterMismatch)
    ov::float16* tensor_data = input_tensor.data<ov::float16>();//data<ov::float16>() 返回一个指向它内部内存的指针，类型是 ov::float16*
                                                                //类型* 变量名 = 对象.模板函数<类型>();
    float* blob_data = (float*)blob.data;
    size_t total_elements = 640 * 640 * 3;
    for (size_t i = 0; i < total_elements; ++i) {
        tensor_data[i] = ov::float16(blob_data[i]);
    }

    // 5. 推理（在每个网格上预测出候选框的 4 个角点坐标、置信度、颜色分类和装甲板类别；把所有预测结果写进输出张量里。）
    infer_request_.set_input_tensor(input_tensor);
    infer_request_.infer();

    // 6. 获取输出并后处理
    auto output_tensor = infer_request_.get_output_tensor(0);
    postProcess(frame, output_tensor, result);

    return result;
}

void YoloDetector::postProcess(cv::Mat& frame, const ov::Tensor& output_tensor, YoloResult& result) {
    ov::Shape shape = output_tensor.get_shape();//在 OpenVINO 里，ov::Shape 是一个专门用来记录张量（Tensor）维度信息的数组
    int N = shape[1];
    int cols = shape[2];

    // 兼容处理：如果模型吐出的是 f16，我们需要转换
    ov::element::Type type = output_tensor.get_element_type();
    bool is_f16 = (type == ov::element::f16);

    //初始化最高置信度和它的索引。
    float max_conf = 0.0f;
    int best_idx = -1;

    for (int i = 0; i < N; ++i) {
        float conf = 0.0f;
        if (is_f16) {
            const ov::float16* data = output_tensor.data<ov::float16>();
            float raw_conf = static_cast<float>(data[i * cols + 8]);
            conf = 1.0f / (1.0f + std::exp(-raw_conf));
        } else {
            const float* data = output_tensor.data<float>();
            float raw_conf = data[i * cols + 8];
            conf = 1.0f / (1.0f + std::exp(-raw_conf)); //Sigmoid 函数
        }

        if (conf > max_conf && conf > conf_threshold_) {
            max_conf = conf;
            best_idx = i;
        }
    }

    if (best_idx != -1) {
        result.detected = true;
        result.confidence = max_conf;
        
        std::vector<cv::Point2f> pts_640;
        if (is_f16) {
            const ov::float16* data = output_tensor.data<ov::float16>();
            pts_640.push_back(cv::Point2f(data[best_idx * cols + 0], data[best_idx * cols + 1]));
            pts_640.push_back(cv::Point2f(data[best_idx * cols + 2], data[best_idx * cols + 3]));
            pts_640.push_back(cv::Point2f(data[best_idx * cols + 4], data[best_idx * cols + 5]));
            pts_640.push_back(cv::Point2f(data[best_idx * cols + 6], data[best_idx * cols + 7]));
        } else {
            const float* data = output_tensor.data<float>();
            pts_640.push_back(cv::Point2f(data[best_idx * cols + 0], data[best_idx * cols + 1]));
            pts_640.push_back(cv::Point2f(data[best_idx * cols + 2], data[best_idx * cols + 3]));
            pts_640.push_back(cv::Point2f(data[best_idx * cols + 4], data[best_idx * cols + 5]));
            pts_640.push_back(cv::Point2f(data[best_idx * cols + 6], data[best_idx * cols + 7]));
        }

        // 坐标还原
        float scale_x = (float)frame.cols / 640.0f;
        float scale_y = (float)frame.rows / 640.0f;
        for (auto& p : pts_640) {
            p.x *= scale_x;
            p.y *= scale_y;
        }
        result.points = pts_640;
    }
}