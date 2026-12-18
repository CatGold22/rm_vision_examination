#pragma once
#include <opencv2/opencv.hpp>
#include <vector>

// 检查这里有没有 struct PnPResult
struct PnPResult {
    bool success = false;
    cv::Mat rvec;//旋
    cv::Mat tvec;//平
    double reproj_error = 0.0;
};

class PnpSolver {
public:
    PnpSolver(cv::Mat camera_matrix, cv::Mat dist_coeffs, double armor_width, double armor_height);
    PnPResult solve(const std::vector<cv::Point2f>& detected_2d_points);//验证

private:
    cv::Mat camera_matrix_;
    cv::Mat dist_coeffs_;
    std::vector<cv::Point3f> obj_points_;
};