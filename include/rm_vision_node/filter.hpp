#pragma once

#include <opencv2/opencv.hpp>
#include <deque> // 双端队列，非常适合做滑动窗口

//滑动平均
class MovingAverageFilter {
public:
    // 构造函数：传入窗口大小 (比如 5，代表平均最近 5 帧)
    explicit MovingAverageFilter(int window_size);
    ~MovingAverageFilter() = default;

    // 核心接口：输入当前帧的平移向量 tvec，返回平滑后的 tvec
    cv::Mat update(const cv::Mat& current_tvec);

    // 清空历史数据（比如目标丢失时调用）
    void reset();

private:
    int window_size_;
    // 用 deque 存储历史 tvec 数据。用 deque 而不是 vector，是因为它头部删除极快
    std::deque<cv::Mat> history_tvec_;
};