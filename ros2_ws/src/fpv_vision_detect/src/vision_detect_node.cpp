#include <algorithm>
#include "vision_detect_node.h"

#include <chrono>
#include <cmath>
#include <iostream>
#include <sstream>
#include <utility>
#include <vector>

#include <ament_index_cpp/get_package_share_directory.hpp>

namespace
{
// LightTrack 构造函数会自己补 ".onnx" 后缀，
// 参数默认值写成完整路径，传给跟踪器之前先去掉后缀保持一致
std::string strip_onnx_suffix(const std::string &path)
{
    const std::string suffix = ".onnx";
    if (path.size() > suffix.size() &&
            path.compare(path.size() - suffix.size(), suffix.size(), suffix) == 0)
    {
        return path.substr(0, path.size() - suffix.size());
    }
    return path;
}
}  // namespace

VisionDetectNode::VisionDetectNode() : Node("vision_detect_node")
{
    /***********************************参数声明***********************************/
    // 模型路径默认从本包 share 目录拼出，可用 ros2 参数覆盖
    const std::string share_dir = ament_index_cpp::get_package_share_directory("fpv_vision_detect");

    declare_parameter<std::string>("yolo_model_path", share_dir + "/model/yolov5/GDUT_UAV.onnx");
    declare_parameter<std::string>("tracker_init_model_path", share_dir + "/model/light_track/lighttrack_init.onnx");
    declare_parameter<std::string>("tracker_update_model_path", share_dir + "/model/light_track/lighttrack_update.onnx");
    declare_parameter<double>("yolo_conf_threshold", 0.4);
    declare_parameter<double>("iou_threshold", 0.45);
    declare_parameter<double>("target_confidence", 0.8);
    declare_parameter<bool>("enable_tracking", true);
    declare_parameter<bool>("show_window", false);
    // 每处理一帧跳过 (process_every_nth_frame_ - 1) 帧，1 = 逐帧处理
    declare_parameter<int>("process_every_nth_frame", 2);

    target_confidence_ = get_parameter("target_confidence").as_double();
    enable_tracking_ = get_parameter("enable_tracking").as_bool();
    show_window_ = get_parameter("show_window").as_bool();
    process_every_nth_frame_ = static_cast<int>(std::max<int64_t>(1, get_parameter("process_every_nth_frame").as_int()));

    /***********************************局部跟踪器初始化***********************************/
    // 加载失败时记录错误并退化为纯 YOLO 检测模式，不让节点直接崩溃
    try
    {
        const std::string init_model = strip_onnx_suffix(get_parameter("tracker_init_model_path").as_string());
        const std::string update_model = strip_onnx_suffix(get_parameter("tracker_update_model_path").as_string());

        siam_tracker_ = new LightTrack(init_model.c_str(), update_model.c_str());
    }
    catch (const std::exception &e)
    {
        RCLCPP_ERROR(this->get_logger(), "Failed to initialize LightTrack, fallback to YOLO-only mode: %s", e.what());
        siam_tracker_ = nullptr;
    }

    /***********************************初始化YOLO检测器***********************************/
    init_yolo_detector();

    /***********************************话题订阅与发布***********************************/
    uav_image_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
                         "/fpv_camera/image_raw",
                         rclcpp::SensorDataQoS().keep_last(1),
                         std::bind(&VisionDetectNode::image_callback, this, std::placeholders::_1)
                     );

    // 结果矩形先置为丢失状态，再启动 60Hz 发布线程
    {
        std::lock_guard<std::mutex> lock(result_mutex_);
        uav_result_rect_ = cv::Rect(-1, -1, -1, -1);
    }

    uav_detect_result_publisher_ = this->create_publisher<fpv_msgs::msg::RectMsg>("/fpv_camera/detect_result", 10);
    // 人类可读的检测调试信息：status/box/score/yolo_inf_ms/proc_fps/ep
    detect_debug_publisher_ = this->create_publisher<std_msgs::msg::String>("/fpv_camera/detect_debug", 10);
    // 标注图像（框/状态/FPS 叠加），rqt_image_view 订阅显示
    detect_image_publisher_ = this->create_publisher<sensor_msgs::msg::Image>("/fpv_camera/detect_image", 1);
    uav_detect_result_thread_ = std::thread(&VisionDetectNode::uav_detect_result_loop, this);
    processing_thread_ = std::thread(&VisionDetectNode::processing_loop, this);

    RCLCPP_INFO(this->get_logger(), "------------vision_detect_node------------");
}

VisionDetectNode::~VisionDetectNode()
{
    processing_running_ = false;
    {
        std::lock_guard<std::mutex> lock(latest_mutex_);
        has_new_frame_ = false;
    }
    frame_cv_.notify_all();
    if (processing_thread_.joinable())
    {
        processing_thread_.join();
    }
    if (uav_detect_result_thread_.joinable())
    {
        result_thread_running_ = false;
        uav_detect_result_thread_.join();
    }
    if (siam_tracker_)
    {
        delete siam_tracker_;
        siam_tracker_ = nullptr;
    }
}

void VisionDetectNode::init_yolo_detector()
{
    DetectorConfig config;
    config.modelPath = get_parameter("yolo_model_path").as_string();
    config.confThreshold = static_cast<float>(get_parameter("yolo_conf_threshold").as_double());
    config.iouThreshold = static_cast<float>(get_parameter("iou_threshold").as_double());
    config.inputWidth = 640;
    config.inputHeight = 640;

    try
    {
        RCLCPP_INFO(this->get_logger(), "Initializing YOLO Detector from: %s", config.modelPath.c_str());
        yolo_detector_ = std::make_unique<YoloDetector>(config);
        RCLCPP_INFO(this->get_logger(), "YOLO Detector Initialized Successfully.");
    }
    catch (const std::exception &e)
    {
        RCLCPP_ERROR(this->get_logger(), "Failed to initialize YOLO Detector: %s", e.what());
    }
}

void VisionDetectNode::uav_detect_result_loop()
{
    rclcpp::WallRate loop_rate(60);

    while (rclcpp::ok() && result_thread_running_)
    {
        fpv_msgs::msg::RectMsg pub_uav_result_rect;
        pub_uav_result_rect.header.stamp = this->now();
        pub_uav_result_rect.depth = 0;

        {
            std::lock_guard<std::mutex> lock(result_mutex_);
            pub_uav_result_rect.x = uav_result_rect_.x;
            pub_uav_result_rect.y = uav_result_rect_.y;
            pub_uav_result_rect.width = uav_result_rect_.width;
            pub_uav_result_rect.height = uav_result_rect_.height;
            if (uav_result_rect_.width >= 0 && last_result_stamp_.nanoseconds() > 0)
            {
                pub_uav_result_rect.header.stamp = last_result_stamp_;
            }
        }

        // 降低日志频率，避免刷屏
        // RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
        //     "Detect_result: %d %d %d %d", uav_result_rect_.x, uav_result_rect_.y,
        //     uav_result_rect_.width, uav_result_rect_.height);

        uav_detect_result_publisher_->publish(pub_uav_result_rect);

        loop_rate.sleep();
    }
}

void VisionDetectNode::image_callback(const sensor_msgs::msg::Image::SharedPtr msg)
{
    // 格式转换 + 纯 YOLO 模式下顺带完成预处理（CPU 重活），
    // 与工作线程正在进行的 GPU 推理并行；积压旧帧自动丢弃。
    cv_bridge::CvImagePtr cv_ptr;
    try
    {
        cv_ptr = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::BGR8);
    }
    catch (cv_bridge::Exception &e)
    {
        RCLCPP_ERROR(this->get_logger(), "cv_bridge exception: %s", e.what());
        return;
    }

    FrameSlot slot;
    slot.frame = cv_ptr->image;
    slot.stamp = this->now() - rclcpp::Duration(0, 4000000);
    if (!enable_tracking_ && yolo_detector_)
    {
        // prepare() 不触碰 ORT 会话，线程安全
        slot.prepared = yolo_detector_->prepare(slot.frame);
    }

    {
        std::lock_guard<std::mutex> lock(latest_mutex_);
        latest_ = std::move(slot);
        has_new_frame_ = true;
    }
    frame_cv_.notify_one();
}

void VisionDetectNode::processing_loop()
{
    while (processing_running_ && rclcpp::ok())
    {
        FrameSlot slot;
        {
            std::unique_lock<std::mutex> lock(latest_mutex_);
            frame_cv_.wait(lock, [this]
            {
                return has_new_frame_ || !processing_running_;
            });
            if (!processing_running_)
            {
                break;
            }
            slot = latest_;
            has_new_frame_ = false;
        }
        process_frame(slot.frame, slot.prepared, slot.stamp);
    }
}

void VisionDetectNode::process_frame(cv::Mat frame, const PreparedInput &prepared, const rclcpp::Time &frame_stamp)
{
    // 隔帧处理：处理能力不足时按参数降帧（结果发布线程仍按 60 Hz 重复最近状态）
    if (process_every_nth_frame_ > 1)
    {
        frame_counter_ = (frame_counter_ + 1) % process_every_nth_frame_;
        if (frame_counter_ != 1)
        {
            return;
        }
    }

    // 计时起点：滚动帧率统计与窗口 FPS 叠加共用
    const double t = (double)cv::getTickCount();
    // 本帧 YOLO 最佳置信度（无检测保持 0，供调试话题引用）
    float best_score = 0;

    // ===========================
    // 2. 模式控制
    // ===========================
    // true: 丢失目标时用YOLO重识别，识别后启动跟踪; false: 纯YOLO检测
    // 跟踪器未加载成功时自动退化为纯检测模式
    bool tracking_active = enable_tracking_ && siam_tracker_ != nullptr;

    cv::Rect result_rect(-1, -1, -1, -1);
    bool target_found = false;
    std::string status_text = "";
    cv::Scalar color = cv::Scalar(0, 255, 0);

    // ===========================
    // 3. 核心逻辑分支
    // ===========================
    bool need_yolo_detection = (!tracking_active) || (tracking_active && light_track_flag_ == 0);

    // 检查检测器是否初始化成功
    if (need_yolo_detection && yolo_detector_)
    {
        // 已预处理的直接推理（GPU），与回调线程的下一帧预处理并行
        std::vector<Detection> results = prepared.blob.empty()
                                         ? yolo_detector_->detect(frame)
                                         : yolo_detector_->detect_prepared(prepared);

        // 寻找最佳目标 (置信度最高)，best_score 为函数级变量供调试信息引用
        cv::Rect best_rect;
        bool has_valid_detection = false;

        for (const auto &det : results)
        {
            if (det.conf > best_score)
            {
                best_score = det.conf;
                best_rect = det.box;
                has_valid_detection = true;
            }
        }

        // --- 检测结果处理 ---
        if (has_valid_detection && best_score > target_confidence_)  // 业务逻辑的过滤阈值，参数可调
        {
            cv::Rect safe_rect = best_rect & cv::Rect(0, 0, frame.cols, frame.rows);

            // 检查框的有效性：放宽近距末段大目标框上限（<=520x420），避免撞击前 1 m 内被误滤除
            if (safe_rect.width > 0 && safe_rect.height > 0 && safe_rect.area() >= 10 &&
                    safe_rect.width <= 520 && safe_rect.height <= 420)
            {
                if (!tracking_active)
                {
                    // [模式A: 仅检测]
                    result_rect = safe_rect;
                    target_found = true;
                    status_text = "YOLO Detect (Score: " + std::to_string(best_score).substr(0, 4) + ")";
                    color = cv::Scalar(0, 0, 255);  // 红色框
                    light_track_flag_ = 0;
                }
                else
                {
                    // [模式B: 跟踪初始化]
                    light_track_flag_ = 1;

                    Bbox box;
                    box.x0 = safe_rect.x;
                    box.y0 = safe_rect.y;
                    box.x1 = safe_rect.x + safe_rect.width;
                    box.y1 = safe_rect.y + safe_rect.height;

                    std::cout << ">>> Tracker Init Start..." << std::endl;
                    siam_tracker_->init(frame.data, box, frame.rows, frame.cols);
                    std::cout << ">>> Tracker Init Done!" << std::endl;

                    result_rect = safe_rect;
                    target_found = true;
                    status_text = "Global Track Init";
                    color = cv::Scalar(255, 0, 0);  // 蓝色框表示初始化
                }
            }
        }
    }

    // ===========================
    // 4. 跟踪逻辑
    // ===========================
    if (tracking_active && light_track_flag_ == 1 && !need_yolo_detection)
    {
        siam_tracker_->track(frame.data);

        cv::Rect rect;
        cxy_wh_2_rect(siam_tracker_->target_pos, siam_tracker_->target_sz, rect);

        cv::Rect safe_rect = rect & cv::Rect(0, 0, frame.cols, frame.rows);

        if (safe_rect.area() > 0 && siam_tracker_->target_pos_change() == 0)
        {
            result_rect = safe_rect;
            target_found = true;
            status_text = "Tracking";
            color = cv::Scalar(0, 255, 0);  // 绿色框
        }
        else
        {
            status_text = "Track Lost";
            light_track_flag_ = 0;  // 丢失，下帧转回 YOLO
        }
    }

    // ===========================
    // 5. 结果更新（立即发布并同步给 60Hz 心跳线程）
    // ===========================
    fpv_msgs::msg::RectMsg immediate_msg;
    immediate_msg.depth = 0;
    if (target_found)
    {
        std::lock_guard<std::mutex> lock(result_mutex_);
        uav_result_rect_ = result_rect;
        last_result_stamp_ = frame_stamp;
        immediate_msg.header.stamp = frame_stamp;
        immediate_msg.x = result_rect.x;
        immediate_msg.y = result_rect.y;
        immediate_msg.width = result_rect.width;
        immediate_msg.height = result_rect.height;
    }
    else
    {
        std::lock_guard<std::mutex> lock(result_mutex_);
        uav_result_rect_ = cv::Rect(-1, -1, -1, -1);
        immediate_msg.header.stamp = this->now();
        immediate_msg.x = -1;
        immediate_msg.y = -1;
        immediate_msg.width = -1;
        immediate_msg.height = -1;
    }
    uav_detect_result_publisher_->publish(immediate_msg);

    // ===========================
    // 5.5 滚动帧率 + 调试话题发布
    // ===========================
    // 滚窗（最近 90 个处理帧，约 1s）计算处理帧率
    process_stamps_.push_back(t);
    if (process_stamps_.size() > 90)
    {
        process_stamps_.erase(process_stamps_.begin());
    }
    if (process_stamps_.size() >= 2)
    {
        const double span_ticks = process_stamps_.back() - process_stamps_.front();
        if (span_ticks > 1e-9)
        {
            rolling_fps_ = cv::getTickFrequency() * (process_stamps_.size() - 1) / span_ticks;
        }
    }

    if (detect_debug_publisher_ != nullptr)
    {
        // 单帧总耗时（含预处理/推理/后处理，不含显示节流帧的 imshow）
        const double proc_ms = (double)cv::getTickCount() - t;
        std_msgs::msg::String debug_msg;
        std::ostringstream oss;
        oss << "status=" << (status_text.empty() ? "Scanning" : status_text)
            << " box=[" << (target_found
                            ? std::to_string(result_rect.x) + "," + std::to_string(result_rect.y) + ","
                            + std::to_string(result_rect.width) + "," + std::to_string(result_rect.height)
                            : std::string("-1,-1,-1,-1"))
            << "] score=" << best_score
            << " yolo_inf_ms=" << (yolo_detector_ ? yolo_detector_->lastInferenceMs() : 0.0)
            << " proc_ms=" << proc_ms * 1000.0 / cv::getTickFrequency()
            << " proc_fps=" << rolling_fps_
            << " ep=" << (yolo_detector_ && yolo_detector_->cudaEnabled() ? "CUDA" : "CPU");
        debug_msg.data = oss.str();
        detect_debug_publisher_->publish(debug_msg);

        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000, "%s", debug_msg.data.c_str());
    }

    // ===========================
    // 6. 标注输出：绘制框/状态/帧率并发布标注图像话题（rqt 可视用，隔帧节流）；
    //    show_window=true 时另弹调试窗口
    // ===========================
    if (++display_counter_ % 3 == 1)
    {
        if (target_found)
        {
            // 根据状态变色的绘制逻辑
            cv::rectangle(frame, result_rect, color, 2);
            cv::putText(frame, status_text, cv::Point(20, 40), cv::FONT_HERSHEY_SIMPLEX, 0.8, color, 2);
        }
        else
        {
            if (!status_text.empty())
            {
                cv::putText(frame, status_text, cv::Point(20, 40), cv::FONT_HERSHEY_SIMPLEX, 0.8, cv::Scalar(0, 0, 255), 2);
            }
        }

        if (yolo_detector_)
        {
            std::string frame_label = "FPS: " + std::to_string(rolling_fps_).substr(0, 5) +
                                      "  EP: " + (yolo_detector_->cudaEnabled() ? "CUDA" : "CPU") +
                                      "  inf: " + std::to_string(yolo_detector_->lastInferenceMs()).substr(0, 5) + "ms";
            cv::putText(frame, frame_label, cv::Point(20, 80), cv::FONT_HERSHEY_SIMPLEX, 0.8, cv::Scalar(255, 255, 0), 2);
        }

        // 发布标注图像：rqt_image_view /fpv_camera/detect_image
        if (detect_image_publisher_ != nullptr && detect_image_publisher_->get_subscription_count() > 0)
        {
            cv_bridge::CvImage out_msg;
            out_msg.header.stamp = this->now();
            out_msg.encoding = sensor_msgs::image_encodings::BGR8;
            out_msg.image = frame;
            const sensor_msgs::msg::Image::SharedPtr img_msg = out_msg.toImageMsg();
            detect_image_publisher_->publish(*img_msg);
        }

        if (show_window_)
        {
            // 窗口只创建/设定一次（namedWindow/resizeWindow 是 X11 往返，不能逐帧调用）
            if (!window_initialized_)
            {
                cv::namedWindow("Result", cv::WINDOW_NORMAL);
                cv::resizeWindow("Result", 640, 640);
                window_initialized_ = true;
            }
            cv::imshow("Result", frame);
            cv::waitKey(1);
        }
    }
}

// 辅助函数保持不变
void VisionDetectNode::cxy_wh_2_rect(const cv::Point &pos, const cv::Point2f &sz, cv::Rect &rect)
{
    rect.x = std::max(0, pos.x - int(sz.x / 2));
    rect.y = std::max(0, pos.y - int(sz.y / 2));
    rect.width = int(sz.x);
    rect.height = int(sz.y);
}
