#include "rm_vision_node/pnp_solver.hpp"

PnpSolver::PnpSolver(cv::Mat camera_matrix, cv::Mat dist_coeffs, double armor_width, double armor_height) {
    camera_matrix_ = camera_matrix;
    dist_coeffs_ = dist_coeffs;
    
    //以中心为原点建立坐标系
    double w = armor_width / 2.0;//学长给的坐标取中点
    double h = armor_height / 2.0;
    
    // 严格按照顺序：左上 -> 左下 -> 右下 -> 右上
    obj_points_ = {
        cv::Point3f(-w,  h, 0), // 左上（图像坐标系中，Y 轴是朝下的）
        cv::Point3f(-w, -h, 0), // 左下
        cv::Point3f( w, -h, 0), // 右下
        cv::Point3f( w,  h, 0)  // 右上
    };
}

PnPResult PnpSolver::solve(const std::vector<cv::Point2f>& detected_2d_points) {
    PnPResult result;
    
    // 1. PnP 解算 (使用 IPPE 算法，专门针对平面物体)
    //（cv::solvePnP(物体点, 图像点, 内参, 畸变, 旋转向量, 平移向量, 是否使用初值, 算法标志)）
    result.success = cv::solvePnP(
        obj_points_, detected_2d_points, 
        camera_matrix_, dist_coeffs_, 
        result.rvec, result.tvec, false, cv::SOLVEPNP_IPPE
    );

    if (!result.success) return result;

    // 2. 重投影验证
    //cv::projectPoints(物体3D点, 旋转, 平移, 内参, 畸变, 输出2D点)
    std::vector<cv::Point2f> reprojected_points;
    cv::projectPoints(
        obj_points_, result.rvec, result.tvec, 
        camera_matrix_, dist_coeffs_, 
        reprojected_points
    );

    // 3. 计算 RMS 误差
    double total_error = 0;
    for (size_t i = 0; i < detected_2d_points.size(); ++i) {
        total_error += cv::norm(detected_2d_points[i] - reprojected_points[i]);//cv::norm 是算两个点之间的欧氏距离（直线距离）
    }
    result.reproj_error = total_error / detected_2d_points.size();

    return result;
}