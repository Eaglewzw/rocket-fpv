#pragma once

#include <memory>
#include <string>
#include <vector>
#include <opencv2/opencv.hpp>
#include <onnxruntime_cxx_api.h>

// 检测结果结构体
struct Detection
{
    cv::Rect box;
    float conf;
    int classId;
};

// 检测器配置参数
struct DetectorConfig
{
    float confThreshold = 0.4f;
    float iouThreshold = 0.45f;
    std::string modelPath;
    int inputWidth = 640;
    int inputHeight = 640;
};

// 预处理产物：letterbox blob 与坐标映射参数。
// prepare() 是纯 CPU 且不触碰 ORT 会话，可在图像回调线程提前完成，
// 与工作线程正在进行的 GPU 推理并行，消除串行等待。
struct PreparedInput
{
    cv::Mat blob;        // 1x3xHxW CV_32F，RGB、归一化到 [0,1]
    float ratio = 1.0f;  // letterbox 缩放比
    int pad_x = 0;       // letterbox 填充
    int pad_y = 0;
};

class YoloDetector
{
public:
    // 构造函数
    explicit YoloDetector(const DetectorConfig &config);

    // 析构函数
    ~YoloDetector() = default;

    // 禁止拷贝，只允许移动
    YoloDetector(const YoloDetector &) = delete;
    YoloDetector &operator=(const YoloDetector &) = delete;

    // 核心检测函数：输入图片，返回检测结果列表（预处理+推理串行）
    std::vector<Detection> detect(const cv::Mat &img);

    // 仅预处理（线程安全：不触碰 ORT 会话）
    PreparedInput prepare(const cv::Mat &img);

    // 输入已由 prepare() 完成时直接推理（GPU）
    std::vector<Detection> detect_prepared(PreparedInput input);

    // 静态辅助函数：将检测结果绘制到图片上
    static void draw(cv::Mat &img, const std::vector<Detection> &objects);

    // 最近一次 ONNX session.Run 的耗时（毫秒，仅推理，不含前后处理）
    double lastInferenceMs() const { return last_inference_ms_; }

    // CUDA ExecutionProvider 是否挂载成功（失败自动回退 CPU）
    bool cudaEnabled() const { return cuda_enabled_; }

private:
    cv::Mat letterbox(const cv::Mat &img, float &ratio, int &pad_x, int &pad_y);
    void nms(std::vector<Detection> &dets, float nms_thresh);
    static float iou(const Detection &a, const Detection &b);

    // 成员变量
    DetectorConfig config_;
    Ort::Env env_;
    Ort::Session session_;
    Ort::AllocatorWithDefaultOptions allocator_;

    std::string input_name_;
    std::string output_name_;

    // 推理耗时与 ExecutionProvider 状态（供节点侧发布调试信息）
    double last_inference_ms_ = 0.0;
    bool cuda_enabled_ = false;
    // 输出张量形状缓存（形状恒定，仅首帧查询）
    int num_anchors_ = 0;
    int data_len_ = 0;
};
