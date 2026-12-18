#include "rm_vision_node/filter.hpp"

MovingAverageFilter::MovingAverageFilter(int window_size) 
    : window_size_(window_size > 0 ? window_size : 1) {}// 窗口是对趣数字的长度限制，窗口大小必须大于0，否则强转为1，防止除0错误

cv::Mat MovingAverageFilter::update(const cv::Mat& current_tvec) {
    // 1. 把新数据加入队列
    history_tvec_.push_back(current_tvec.clone()); // clone深拷贝，好防止内存冲突

    // 2. 如果超过窗口大小，把最老的扔掉
    if (history_tvec_.size() > static_cast<size_t>(window_size_)) {
        history_tvec_.pop_front();//删掉（pop）最old的
    }

    // 3. 计算平均值 (滑动平均)
    cv::Mat sum = cv::Mat::zeros(3, 1, CV_64F);
    for (const auto& tvec : history_tvec_) {
        sum += tvec;
    }
    
    return sum / static_cast<double>(history_tvec_.size());
}

void MovingAverageFilter::reset() {
    history_tvec_.clear();
}