#include "yolodetector.h"

#include "deepsort.h"

#include <algorithm>

static Logger gLogger_;
const int kOutputSize = kMaxNumOutputBbox * sizeof(Detection) / sizeof(float) + 1;


YoloDetector:: YoloDetector(const std::string engine_name, const int model_type, const double yolo_score_minimum)
    : yolo_score_minimum_(yolo_score_minimum)
{
    Init(engine_name, model_type);
}

YoloDetector::~YoloDetector()
{
    cudaStreamDestroy(stream_);
    CUDA_CHECK(cudaFree(device_buffers_[0]));
    CUDA_CHECK(cudaFree(device_buffers_[1]));
    CUDA_CHECK(cudaFree(decode_ptr_device_));
    delete[] decode_ptr_host_;
    delete[] output_buffer_host_;
    cuda_preprocess_destroy();
    // Destroy the engine
    delete context_;
    delete engine_;
    delete runtime_;
}

void YoloDetector::InitDeepsort(std::string engine_name)
{
    deep_sort_ =  new DeepSort(engine_name, 128, 256, kGpuId, &gLogger_);
}

void YoloDetector::Init(const std::string engine_name, const int model_type)
{
    cudaSetDevice(kGpuId);

    runtime_ = nullptr;
    engine_ = nullptr;
    context_ = nullptr;

    std::string engine_name_copy = engine_name;
    //加载engine路径
    DeserializeEngine(engine_name_copy, &runtime_, &engine_, &context_);
    CUDA_CHECK(cudaStreamCreate(&stream_));
    // Init CUDA preprocessing
    cuda_preprocess_init(kMaxInputImageSize);
    // Prepare cpu and gpu buffers
    auto out_dims = engine_->getBindingDimensions(1);
    model_bboxes_ = out_dims.d[0];
    cuda_post_process_ = "g";
    output_buffer_host_ = nullptr;
    decode_ptr_host_ = nullptr;
    decode_ptr_device_ = nullptr;
    PrepareBuffers(engine_, &device_buffers_[0], &device_buffers_[1], &output_buffer_host_, &decode_ptr_host_,
                   &decode_ptr_device_, cuda_post_process_);
}

void YoloDetector::RunYoloDet(std::vector<CvDetection>& detection_results, std::vector<cv::Mat>& image_batch, const bool architecture_arm64)
{
    std::vector<std::vector<Detection>> res_batch;
    // Preprocess
    cuda_batch_preprocess(image_batch, device_buffers_[0], kInputW, kInputH, stream_);

    // Run inference
    Infer(*context_, stream_, (void**)device_buffers_, output_buffer_host_, kBatchSize, decode_ptr_host_,
              decode_ptr_device_, model_bboxes_, cuda_post_process_);
    
    batch_process(res_batch, decode_ptr_host_, image_batch.size(), bbox_element, image_batch);
    if(res_batch[0].size() == 0)
    {
        return;
    }

    draw_bbox(image_batch, res_batch);
    //但我这里每次只检测一张
    //目标框数据类型转为cv Rect格式
    detection_results = Yolov5Detection2CVRect(image_batch[0], res_batch[0]);
}

void YoloDetector::RunDeepsort(std::vector<CvDetection>& detection_results, cv::Mat& image)
{
    std::vector<DetectBox> deep_sort_detect_boxes;
    for(int i = 0 ; i < detection_results.size(); ++i)
    {
        cv::Rect r = detection_results[i].rect;
        DetectBox dd(r.x, r.y, r.x + r.width, r.y + r.height, detection_results[i].score, detection_results[i].class_id);
        deep_sort_detect_boxes.push_back(dd);
    }

    deep_sort_->sort(image, deep_sort_detect_boxes);
    /*
    float x1, y1, x2, y2;
    float confidence;
    float classID;
    float trackID;
    */
    // 很奇怪 size 为0 也去不出来数据 但是可以通过showDetection 画出来
    deep_sort_->showDetection(image,deep_sort_detect_boxes);

    DeepsortDetection2CvRect(deep_sort_detect_boxes, detection_results);
}

std::vector<CvDetection> YoloDetector::Yolov5Detection2CVRect(cv::Mat image ,std::vector<Detection> det_results)
{
    std::vector<CvDetection> det_cv_results;
    for(int i = 0; i<det_results.size();++i)
    {
        //Todo 考虑后面一张图片内有多组class 0 1 2 的情况保证框的分类准确
        if(det_results[i].conf >= yolo_score_minimum_)
        {
            CvDetection cvdetection;
            cvdetection.class_id = det_results[i].class_id;
            cvdetection.score = det_results[i].conf;
            cv::Rect rect = get_rect(image,det_results[i].bbox);
            cvdetection.rect = cv::Rect2d(rect.x, rect.y, rect.width, rect.height); 
            det_cv_results.push_back(cvdetection);
        }
    }
    std::sort(det_cv_results.begin(), det_cv_results.end(), CompareByPixelXY);
    return det_cv_results;
}

// 转换函数
void YoloDetector::DeepsortDetection2CvRect(const std::vector<DetectBox>& deep_sort_detect_boxes, 
                       std::vector<CvDetection>& detection_results) 
{
    detection_results.clear(); 
    for (const auto& box : deep_sort_detect_boxes) 
    {
        CvDetection detection;
        detection.class_id = static_cast<int>(box.classID); // 转换类ID
        detection.track_id = static_cast<int>(box.trackID); // 转换类ID
        detection.score = box.confidence; // 设置置信度
        detection.rect = cv::Rect2d(box.x1, box.y1, box.x2 - box.x1, box.y2 - box.y1); // 设置矩形框
        
        detection_results.push_back(detection); // 添加到结果集
    }
    std::sort(detection_results.begin(), detection_results.end(), CompareByPixelXY);
}

void YoloDetector::DeserializeEngine(std::string& engine_name, IRuntime** runtime, ICudaEngine** engine, IExecutionContext** context)
{
    std::ifstream file(engine_name, std::ios::binary);
    if (!file.good())
     {
        std::cerr << "read " << engine_name << " error!" << std::endl;
        assert(false);
    }
    size_t size = 0;
    file.seekg(0, file.end);
    size = file.tellg();
    file.seekg(0, file.beg);
    char* serialized_engine = new char[size];
    assert(serialized_engine);
    file.read(serialized_engine, size);
    file.close();

    *runtime = createInferRuntime(gLogger_);
    assert(*runtime);
    *engine = (*runtime)->deserializeCudaEngine(serialized_engine, size);
    assert(*engine);
    *context = (*engine)->createExecutionContext();
    assert(*context);
    delete[] serialized_engine;
}

void YoloDetector::PrepareBuffers(ICudaEngine* engine, float** input_buffer_device, float** output_buffer_device,
                    float** output_buffer_host, float** decode_ptr_host, float** decode_ptr_device,
                    std::string cuda_post_process)
{
    assert(engine->getNbBindings() == 2);
    // In order to bind the buffers, we need to know the names of the input and output tensors.
    // Note that indices are guaranteed to be less than IEngine::getNbBindings()
    const int inputIndex = engine->getBindingIndex(kInputTensorName);
    const int outputIndex = engine->getBindingIndex(kOutputTensorName);
    assert(inputIndex == 0);
    assert(outputIndex == 1);
    // Create GPU buffers on device
    CUDA_CHECK(cudaMalloc((void**)input_buffer_device, kBatchSize * 3 * kInputH * kInputW * sizeof(float)));
    CUDA_CHECK(cudaMalloc((void**)output_buffer_device, kBatchSize * kOutputSize * sizeof(float)));
    if (cuda_post_process == "c") 
    {
        *output_buffer_host = new float[kBatchSize * kOutputSize];
    } 
    else if (cuda_post_process == "g") 
    {
        if (kBatchSize > 1) 
        {
            std::cerr << "Do not yet support GPU post processing for multiple batches" << std::endl;
            exit(0);
        }
        // Allocate memory for decode_ptr_host and copy to device
        *decode_ptr_host = new float[1 + kMaxNumOutputBbox * bbox_element];
        CUDA_CHECK(cudaMalloc((void**)decode_ptr_device, sizeof(float) * (1 + kMaxNumOutputBbox * bbox_element)));
    }
}

void YoloDetector::Infer(IExecutionContext& context, cudaStream_t& stream, void** buffers, float* output, int batchsize,
           float* decode_ptr_host, float* decode_ptr_device, int model_bboxes, std::string cuda_post_process)
{  
    // infer on the batch asynchronously, and DMA output back to host
    auto start = std::chrono::system_clock::now();
    context.enqueue(batchsize, buffers, stream, nullptr);
    if (cuda_post_process == "c") 
    {
        CUDA_CHECK(cudaMemcpyAsync(output, buffers[1], batchsize * kOutputSize * sizeof(float), cudaMemcpyDeviceToHost,
                                   stream));
        auto end = std::chrono::system_clock::now();
        std::cout << "inference time: " << std::chrono::duration_cast<std::chrono::milliseconds>(end - start).count()
                  << "ms" << std::endl;
    } 
    else if (cuda_post_process == "g") 
    {
        CUDA_CHECK(
                cudaMemsetAsync(decode_ptr_device, 0, sizeof(float) * (1 + kMaxNumOutputBbox * bbox_element), stream));
        cuda_decode((float*)buffers[1], model_bboxes, kConfThresh, decode_ptr_device, kMaxNumOutputBbox, stream);
        cuda_nms(decode_ptr_device, kNmsThresh, kMaxNumOutputBbox, stream);  //cuda nms
        CUDA_CHECK(cudaMemcpyAsync(decode_ptr_host, decode_ptr_device,
                                   sizeof(float) * (1 + kMaxNumOutputBbox * bbox_element), cudaMemcpyDeviceToHost,
                                   stream));
        auto end = std::chrono::system_clock::now();
        std::cout << "inference and gpu postprocess time: "
                  << std::chrono::duration_cast<std::chrono::milliseconds>(end - start).count() << "ms" << std::endl;
    }

    CUDA_CHECK(cudaStreamSynchronize(stream));
}

bool YoloDetector::CompareByClassId(const CvDetection& a, const CvDetection& b)
{
    //根据类别从小到大排序
    return a.class_id < b.class_id;
}

bool YoloDetector::CompareByPixelX(const CvDetection& a, const CvDetection& b)
{
    //根据x轴像素值从小到大排序
    return a.rect.x < b.rect.x;
}

bool YoloDetector::CompareByPixelXY(const CvDetection& a, const CvDetection& b)
{
    // 同时根据x轴和y轴的值从小到大排序
    if (a.rect.x == b.rect.x)
        return a.rect.y < b.rect.y; // 如果x相同，比较y
    return a.rect.x < b.rect.x; // 否则比较x
}
