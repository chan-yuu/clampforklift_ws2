#include "camera_dev/cameranode.h"

#include <opencv2/core/cuda.hpp>
#include <opencv2/cudawarping.hpp>
PLUGINLIB_EXPORT_CLASS(camera_dev::CameraNode, nodelet::Nodelet)
namespace camera_dev
{
    CameraNode::CameraNode()
        : it_(nullptr), is_alive_(false), is_running_(false)
    {
    }

    CameraNode::~CameraNode()
    {
        CloseDevice();
        if (query_thread_.joinable())
        {
            query_thread_.join();
        }
    }

    void CameraNode::onInit()
    {
        Init();
    }

    void CameraNode::Init()
    {
        std::string pub_topic_name_rgb;
        std::string pub_topic_name_camera_info;
        std::string sub_topic_name_camera_state;
        ros::NodeHandle nh = getNodeHandle();
        // ROS stream parameters
        nh.getParam("algorothm_hz", algorithm_hz_); 
        nh.getParam("debug_mode", debug_mode_);  
        nh.getParam("enable_distortion_rectify", enable_distortion_rectify_);  

        // Initialize device ID (can be parameterized)
        int image_width,image_height;
        nh.getParam("/device_info/id", device_id_);
        nh.getParam("/device_info/image_width", image_width);
        nh.getParam("/device_info/image_height", image_height);

        // Topics
        nh.getParam("pub_topic_name/rgb_image", pub_topic_name_rgb);
        nh.getParam("pub_topic_name/camera_info", pub_topic_name_camera_info);
        nh.getParam("sub_topic_name/camera_state", sub_topic_name_camera_state);

        // Camera parameters
        nh.getParam("camera_params/fx", fx_);
        nh.getParam("camera_params/fy", fy_);
        nh.getParam("camera_params/cx", cx_);
        nh.getParam("camera_params/cy", cy_);
        nh.getParam("camera_params/ra_distortion1", ra_distortion1_);
        nh.getParam("camera_params/ra_distortion2", ra_distortion2_);
        nh.getParam("camera_params/tan_distortion1", tan_distortion1_);
        nh.getParam("camera_params/tan_distortion2", tan_distortion2_);

        camera_intrinsic_matrix_mat_ = (cv::Mat_<double>(3, 3) <<
                                        fx_, 0, cx_,
                                        0, fy_, cy_,
                                        0, 0, 1);
 

        camera_dist_coeffs_mat_ = (cv::Mat_<double>(1, 4) << 
                                    ra_distortion1_,
                                    ra_distortion2_, 
                                    tan_distortion1_,
                                    tan_distortion2_);
        cv::Size image_size(1920, 1080); 
        cv::initUndistortRectifyMap(camera_intrinsic_matrix_mat_, camera_dist_coeffs_mat_, cv::Mat(),
                                    camera_intrinsic_matrix_mat_, image_size, CV_32FC1, undistorted_map1, undistorted_map2);
        // Initialize publishers
        it_ = new image_transport::ImageTransport(nh);
        rgb_image_pub_ = it_->advertise(pub_topic_name_rgb, 1);
        camera_info_pub_ = nh.advertise<sensor_msgs::CameraInfo>(pub_topic_name_camera_info, 1);
        //camera_state_sub_  = nh.subscribe(sub_topic_name_camera_state, 1, &CameraNode::CameraStateCallBack, this);
        // Initialize services
        // toggle_sensor_srv_ = nh.advertiseService("toggle_sensor", &CameraNode::ToggleSensorCallback, this);
        // reset_srv_ = nh.advertiseService("reset_sensor", &CameraNode::ResetCallback, this);

        // Initialize camera_info message
        camera_info_msg_.header.frame_id = "camera_frame";
        camera_info_msg_.height = image_height; // Will be set dynamically
        camera_info_msg_.width = image_width;
        camera_info_msg_.distortion_model = "plumb_bob";
        camera_info_msg_.D = {ra_distortion1_, ra_distortion2_, tan_distortion1_, tan_distortion2_, 0.0};
        camera_info_msg_.K = {fx_, 0, cx_,
                               0, fy_, cy_,
                               0, 0, 1};
        camera_info_msg_.R = {1, 0, 0,
                               0, 1, 0,
                               0, 0, 1};
        camera_info_msg_.P = {fx_, 0, cx_, 0,
                               0, fy_, cy_, 0,
                               0, 0, 1, 0};


        // Start the camera device
        StartDevice();

        // Start the query thread
        is_running_ = true;
        query_thread_ = std::thread(&CameraNode::QueryCamera, this);

        // Initialize timer to check connection 控制权让给外部
        init_timer_ = nh.createWallTimer(ros::WallDuration(2.0), &CameraNode::TimerCallback, this);
    }

    void CameraNode::StartDevice()
    {
        std::lock_guard<std::mutex> lock(device_mutex_);
        if (!cap_.isOpened())
        {
            cap_.open(device_id_);
            if (cap_.isOpened())
            {
                ROS_INFO("\033[32mSuccessfully opened camera device %d\033[0m", device_id_);
                is_alive_ = true;
                //cap_.set(cv::CAP_PROP_FPS, algorithm_hz_);
                double actual_fps = cap_.get(cv::CAP_PROP_FPS);
                ROS_INFO("Camera FPS is: %f", actual_fps);
                if(algorithm_hz_ > actual_fps)
                {
                    algorithm_hz_ = actual_fps;
                    ROS_INFO("\033[32mAlgorithm hz reset to  %d\033[0m", algorithm_hz_);
                }
            }
            else
            {
                ROS_ERROR("\033[31mFailed to open camera device %d\033[0m", device_id_);
                is_alive_ = false;
            }
        }
    }

    void CameraNode::CloseDevice()
    {
        std::lock_guard<std::mutex> lock(device_mutex_);
        if (cap_.isOpened())
        {
            cap_.release();
            ROS_INFO("\033[34mCamera device %d closed\033[0m", device_id_);
        }
        is_alive_ = false;
    }

    void CameraNode::StartQuery() 
    {
        if (!is_running_) 
        {
            is_running_ = true;
            query_thread_ = std::thread(&CameraNode::QueryCamera, this);
        }
    }

    void CameraNode::StopQuery() 
    {
        if (is_running_) 
        {
            is_running_ = false;
            if (query_thread_.joinable()) 
            {
                query_thread_.join();
            }
        }
    }
    void CameraNode::QueryCamera()
    {
        if (cv::cuda::getCudaEnabledDeviceCount() > 0) 
        {
            ROS_INFO("\033[32mCUDA is enabled in OpenCV!\033[0m");
            // 初始化 CUDA 设备
            cv::cuda::setDevice(0);
        } 
        else 
        {
            ROS_INFO("\033[31mCUDA is NOT enabled in OpenCV!\033[0m");
        }
        ros::Rate loop_rate(algorithm_hz_);
        while (is_running_ && ros::ok())
        {
            {
                std::lock_guard<std::mutex> lock(device_mutex_);
                if (cap_.isOpened())
                {
                    cv::Mat frame;
                    if (cap_.read(frame))
                    {
                        if (debug_mode_)
                        {
                            ROS_INFO("\033[33mTrying to capture frame from camera!\033[0m");
                        }
                        is_alive_ = true;

                        if(enable_distortion_rectify_)
                        {
                            // cv::Mat undistorted_rgb_image;
                            // cv::remap(frame, undistorted_rgb_image, undistorted_map1, undistorted_map2, cv::INTER_LINEAR);
                            // frame = undistorted_rgb_image;


                            cv::cuda::GpuMat origin_gpu_mat(frame);
                            cv::cuda::GpuMat undistorted_gpu_mat(origin_gpu_mat.size(),origin_gpu_mat.type());
                            
                            cv::cuda::GpuMat m_mapx(undistorted_map1);
                            cv::cuda::GpuMat m_mapy(undistorted_map2);

                            cv::cuda::remap(origin_gpu_mat, undistorted_gpu_mat, m_mapx, m_mapy, cv::INTER_LINEAR);

                            cv::Mat undistorted_rgb_image;
                            undistorted_gpu_mat.download(undistorted_rgb_image);
                            frame = undistorted_rgb_image;
                        }

                        // Convert to ROS Image message
                        std_msgs::Header header;
                        header.stamp = ros::Time::now();
                        header.frame_id = "camera_frame";

                        sensor_msgs::ImagePtr img_msg = cv_bridge::CvImage(header, "bgr8", frame).toImageMsg();

                        // Publish image
                        rgb_image_pub_.publish(img_msg);

                        // Publish camera_info
                        camera_info_msg_.header = header;
                        camera_info_pub_.publish(camera_info_msg_);

                        if (debug_mode_)
                        {
                            ROS_INFO("\033[32mPublished image and camera info\033[0m");
                        }
                    }
                    else
                    {
                        ROS_WARN("\033[31mFailed to read frame from camera\033[0m");
                        is_alive_ = false;
                    }
                }
                else
                {
                    ROS_WARN("\033[31mFailed to open camera  %d \033[0m", device_id_);
                    is_alive_ = false;
                }
            }

            loop_rate.sleep();
        }
    }

    void CameraNode::CameraStateCallBack(const std_msgs::Int8& msg)
    {
        switch(msg.data)
        {   
            // 0 1 相机不开 开的时候也需要关闭
            case 0:
            {
                if(is_alive_ || is_running_)
                {
                    StopQuery();
                    CloseDevice();
                }
            }break;
            case 1:
            {
                if(is_alive_ || is_running_)
                {
                    StopQuery();
                    CloseDevice();
                }
            }break;
            case 2:
            {
                if(!is_alive_)
                {
                    StartDevice();
                    StartQuery();
                }
            }break;
            default:
            {
                ROS_WARN("\033[31mError camera state %d \033[0m", msg.data);
            }break;
        }
    }

    void CameraNode::TimerCallback(const ros::WallTimerEvent& event)
    {
        if (!is_alive_)
        {
            ROS_WARN("\033[31mCamera connection lost. Attempting to reconnect...\033[0m");
            CloseDevice();
            StartDevice();
        }
    }

    // bool CameraNode::ToggleSensorCallback(std_srvs::SetBool::Request &req, std_srvs::SetBool::Response &res)
    // {
    //     if (req.data)
    //     {
    //         // 启动摄像头
    //         if (!is_running_)
    //         {
    //             StartQuery();
    //             res.message = "Camera sensor started.";
    //             res.success = true;
    //         }
    //         else
    //         {
    //             res.message = "Camera sensor is already running.";
    //             res.success = false;
    //         }
    //     }
    //     else
    //     {
    //         // 停止摄像头
    //         if (is_running_)
    //         {
    //             StopQuery();
    //             res.message = "Camera sensor stopped.";
    //             res.success = true;
    //         }
    //         else
    //         {
    //             res.message = "Camera sensor is not running.";
    //             res.success = false;
    //         }
    //     }
    //     return true;
    // }

    // bool CameraNode::ResetCallback(std_srvs::SetBool::Request &req, std_srvs::SetBool::Response &res)
    // {
    //     std::lock_guard<std::mutex> lock(device_mutex_);

    //     // 关闭当前摄像头
    //     if (cap_.isOpened())
    //     {
    //         cap_.release();
    //         ROS_INFO("Camera released.");
    //     }

    //     // 尝试重新打开摄像头
    //     cap_.open(device_id_);
    //     if (cap_.isOpened())
    //     {
    //         ROS_INFO("Camera sensor has been reset successfully.");
    //         is_alive_ = true;
    //         res.success = true;
    //         res.message = "Camera sensor reset successfully.";
    //     }
    //     else
    //     {
    //         ROS_ERROR("Failed to reset the camera sensor.");
    //         is_alive_ = false;
    //         res.success = false;
    //         res.message = "Failed to reset camera sensor.";
    //     }

    //     return true;
    // }

} // namespace camera_dev
