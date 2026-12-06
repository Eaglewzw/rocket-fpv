#pragma once

#include <atomic>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include <opencv2/core/mat.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/string.hpp>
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

    // 图像回调：只做格式转换并把最新帧递给处理线程（重活不占执行器）
    void image_callback(const sensor_msgs::msg::Image::SharedPtr msg);

    // 处理线程：始终取最新帧执行检测管线，积压旧帧直接丢弃
    void processing_loop();

    // 单帧检测管线（YOLO/跟踪/结果更新/调试发布/显示）；prepared 为空时走串行 detect()
    void process_frame(cv::Mat frame, const PreparedInput &prepared, const rclcpp::Time &frame_stamp);

    // 60Hz 结果发布线程：无新帧也重复发布最近状态
    void uav_detect_result_loop();

    // 辅助函数：跟踪器中心坐标 + 尺寸转左上角矩形
    void cxy_wh_2_rect(const cv::Point &pos, const cv::Point2f &sz, cv::Rect &rect);

    /************************话题与参数************************/
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr uav_image_sub_;
    rclcpp::Publisher<fpv_msgs::msg::RectMsg>::SharedPtr uav_detect_result_publisher_;
    // 人类可读的检测调试信息（模式、框、置信度、推理耗时、帧率、EP），逐处理帧发布
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr detect_debug_publisher_;
    // 带检测框/状态/FPS 叠加的标注图像（rqt_image_view 可视用）
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr detect_image_publisher_;

    // 丢失目标时是否用 YOLO 重识别并重启跟踪
    bool enable_tracking_ = true;
    // 是否弹出显示窗口并绘制框与状态文字（无头环境保持 false）
    bool show_window_ = false;
    int process_every_nth_frame_ = 2;
    int frame_counter_ = 0;
    // YOLO 最佳候选的业务过滤阈值
    double target_confidence_ = 0.8;

    /************************帧率统计（处理线程单线程访问）************************/
    // 最近处理帧的完成时刻，滚窗算处理帧率
    std::vector<double> process_stamps_;
    double rolling_fps_ = 0.0;

    /************************推理流水线************************/
    // 最新帧槽位：原始帧 + 纯 YOLO 模式下回调线程完成的预处理产物。
    // 预处理（CPU）与工作线程正在进行的推理（GPU）并行，消除串行等待。
    struct FrameSlot
    {
        cv::Mat frame;
        PreparedInput prepared;
        rclcpp::Time stamp{0, 0, RCL_ROS_TIME};
    };
    std::thread processing_thread_;
    std::condition_variable frame_cv_;
    std::mutex latest_mutex_;
    FrameSlot latest_;
    bool has_new_frame_ = false;
    std::atomic<bool> processing_running_{true};
    // 窗口显示节流计数（imshow/waitKey 开销大，隔帧显示）
    int display_counter_ = 0;
    // Result 窗口仅初始化一次
    bool window_initialized_ = false;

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
    rclcpp::Time last_result_stamp_{0, 0, RCL_ROS_TIME};
};
