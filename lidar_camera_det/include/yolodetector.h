#ifndef YoloDetector_H
#define YoloDetector_H
#include "cuda_utils.h"
#include "logging.h"
#include "utils.h"
#include "preprocess.h"
#include "postprocess.h"
#include "model.h"

#include <iostream>
#include <chrono>
#include <cmath>


#include "lidar_camera_det_type.h"
#include "datatype.h"

using namespace nvinfer1;
class DeepSort;
class YoloDetector
{
public:
    explicit YoloDetector(const std::string engine_name, const int model_type, const double yolo_score_minimum);
    ~YoloDetector();
    void InitDeepsort(std::string engine_name);
    void RunYoloDet(std::vector<CvDetection>& detection_results, std::vector<cv::Mat>& image_batch, const bool architecture_arm64);
    void RunDeepsort(std::vector<CvDetection>& detection_results, cv::Mat& images);
private:
    void Init(const std::string engine_name, const int model_type);
    static bool CompareByClassId(const CvDetection& a, const CvDetection& b);
    static bool CompareByPixelX(const CvDetection& a, const CvDetection& b);
    static bool CompareByPixelXY(const CvDetection& a, const CvDetection& b);
    std::vector<CvDetection> Yolov5Detection2CVRect(cv::Mat image ,std::vector<Detection> det_results);
    void DeepsortDetection2CvRect(const std::vector<DetectBox>& deep_sort_detect_boxes, 
                       std::vector<CvDetection>& detection_results); 

    /*********************************************************************************/
    //Yolo Det
    void DeserializeEngine(std::string& engine_name, IRuntime** runtime, ICudaEngine** engine, IExecutionContext** context);
    void PrepareBuffers(ICudaEngine* engine, float** input_buffer_device, float** output_buffer_device,
                    float** output_buffer_host, float** decode_ptr_host, float** decode_ptr_device,
                    std::string cuda_post_process); 
    void Infer(IExecutionContext& context, cudaStream_t& stream, void** buffers, float* output, int batchsize,
           float* decode_ptr_host, float* decode_ptr_device, int model_bboxes, std::string cuda_post_process);
    /*********************************************************************************/
private:
    /****************************/
    //Yolov5 Det
    cv::Mat received_rgb_image_;
    IRuntime* runtime_;
    ICudaEngine* engine_;
    IExecutionContext* context_;
    cudaStream_t stream_;
    //base_link
    std::string cuda_post_process_;
    int model_bboxes_;
    // Prepare cpu and gpu buffers
    float* device_buffers_[2];
    float* output_buffer_host_;
    float* decode_ptr_host_;
    float* decode_ptr_device_;

    double yolo_score_minimum_;

    DeepSort* deep_sort_;
};

#endif //YoloDetector_H
