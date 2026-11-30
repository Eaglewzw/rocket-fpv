#pragma once

#include <atomic>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include <opencv2/core/mat.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <cv_bridge/cv_bridge.h>
#include <fpv_msgs/msg/rect_msg.hpp>

#include "light_track.h"
#include "yolo_detector.h"

// FPV 无人机检测节点：YOLO 全局检测 + LightTrack 局部跟踪，
// 以 60Hz 把最近的目标矩形发布到 /fpv_camera/detect_result（丢失时 width = -1）。
class VisionDetectNode : public rclcpp::Node
{
public:
    VisionDetectNode();

    // 析构函数释放资源
    ~VisionDetectNode();

private:
    // 初始化 YOLO 检测器
    void init_yolo_detector();

    // 图像回调：检测/跟踪一帧并更新最近结果
    void image_callback(const sensor_msgs::msg::Image::SharedPtr msg);

    // 60Hz 结果发布线程：无新帧也重复发布最近状态
    void uav_detect_result_loop();

    // 辅助函数：跟踪器中心坐标 + 尺寸转左上角矩形
    void cxy_wh_2_rect(const cv::Point &pos, const cv::Point2f &sz, cv::Rect &rect);

    /************************话题与参数************************/
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr uav_image_sub_;
    rclcpp::Publisher<fpv_msgs::msg::RectMsg>::SharedPtr uav_detect_result_publisher_;

    // 丢失目标时是否用 YOLO 重识别并重启跟踪
    bool enable_tracking_ = true;
    // 是否弹出显示窗口并绘制框与状态文字（无头环境保持 false）
    bool show_window_ = false;
    int process_every_nth_frame_ = 2;
    int frame_counter_ = 0;
    // YOLO 最佳候选的业务过滤阈值
    double target_confidence_ = 0.8;

    /************************LightTrack跟踪部分************************/
    LightTrack *siam_tracker_ = nullptr;
    // 0：等待 YOLO 检测；1：跟踪中
    int light_track_flag_ = 0;

    /************************YOLO Detector 资源成员变量************************/
    std::unique_ptr<YoloDetector> yolo_detector_;

    /************************结果发布线程************************/
    std::thread uav_detect_result_thread_;
    std::atomic<bool> result_thread_running_{true};
    std::mutex result_mutex_;
    cv::Rect uav_result_rect_{-1, -1, -1, -1};
};
