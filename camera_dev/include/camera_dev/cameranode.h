#ifndef CAMERA_NODE_H
#define CAMERA_NODE_H

#include <nodelet/nodelet.h>
#include <pluginlib/class_list_macros.h>
#include <ros/ros.h>
#include <ros/package.h>
#include <cv_bridge/cv_bridge.h>
#include <sensor_msgs/Image.h>
#include <sensor_msgs/CameraInfo.h>
#include <image_transport/image_transport.h>
#include <std_msgs/Int8.h>
// #include <std_srvs/SetBool.h>
#include <thread>
#include <mutex>

#include <opencv2/opencv.hpp>

namespace camera_dev
{
    class CameraNode : public nodelet::Nodelet
    {
    public:
        CameraNode();
        virtual ~CameraNode();

    private:
        virtual void onInit();
        void Init();
        void CloseDevice();
        void StartDevice();
        void StartQuery(); 
        void StopQuery(); 
        void QueryCamera();
        void CameraStateCallBack(const std_msgs::Int8& msg);
        // bool ToggleSensorCallback(std_srvs::SetBool::Request &req, std_srvs::SetBool::Response &res);
        // bool ResetCallback(std_srvs::SetBool::Request &req, std_srvs::SetBool::Response &res);

        void TimerCallback(const ros::WallTimerEvent& event);

        int device_id_;
        std::thread query_thread_;
        bool enable_distortion_rectify_;
        bool is_alive_;
        bool is_running_;
        std::mutex device_mutex_;

        // Parameters
        int algorithm_hz_;
        bool debug_mode_;

        // Camera parameters
        double fx_, fy_, cx_, cy_;
        double ra_distortion1_, ra_distortion2_;
        double tan_distortion1_, tan_distortion2_;

        cv::Mat camera_intrinsic_matrix_mat_; 
        //相机畸变矩阵
        cv::Mat camera_dist_coeffs_mat_;
        cv::Mat undistorted_map1;
        cv::Mat undistorted_map2;

        image_transport::ImageTransport* it_;
        image_transport::Publisher rgb_image_pub_;
        ros::Publisher camera_info_pub_;
        ros::Subscriber camera_state_sub_;
        // 不使用服务
        // ros::ServiceServer toggle_sensor_srv_;
        // ros::ServiceServer reset_srv_;
        ros::WallTimer init_timer_;

        cv::VideoCapture cap_;
        sensor_msgs::CameraInfo camera_info_msg_;
    };
} // namespace camera_dev

#endif // CAMERA_NODE_H
