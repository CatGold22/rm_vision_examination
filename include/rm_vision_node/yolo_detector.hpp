#pragma once
#include <opencv2/opencv.hpp>
#include <vector>
#include <string>
#include <openvino/openvino.hpp>

// 检查这里有没有 struct YoloResult
struct YoloResult {
    bool detected = false;
    int class_id = -1;
    float confidence = 0.0f;
    std::vector<cv::Point2f> points;
};

class YoloDetector {
public:
    YoloDetector();
    ~YoloDetector() = default;//为了以后扩展，比如初始化OpenVINO对象，或者释放资源等喵～

    // 注意这里是 bool，不要写成 void
    bool loadModel(const std::string& model_path, float conf_threshold);
    void setConfidenceThreshold(float new_thres);
    YoloResult detect(cv::Mat& frame);

private:
    // 替换掉 cv::dnn::Net
    ov::Core core_; 
    ov::CompiledModel compiled_model_;
    ov::InferRequest infer_request_;

    float conf_threshold_ = 0.8f;
    
    void postProcess(cv::Mat& frame, const ov::Tensor& output_tensor, YoloResult& result);
};