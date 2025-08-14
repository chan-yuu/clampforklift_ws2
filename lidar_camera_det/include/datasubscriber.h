#ifndef DATA_SUBSCRIBER_H
#define DATA_SUBSCRIBER_H

#include <thread>
#include <mutex>
#include <iostream>
#include <limits>

#include <ros/ros.h>
#include <std_msgs/Float64.h>
#include <sensor_msgs/Image.h>
#include <sensor_msgs/PointCloud2.h>
#include <nav_msgs/Odometry.h>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/core/types.hpp>
#include <tf/tf.h>

#include <pcl_ros/point_cloud.h>
#include <pcl/point_types.h>

// Message Filters
#include <message_filters/subscriber.h>
#include <message_filters/synchronizer.h>
#include <message_filters/sync_policies/approximate_time.h>

#include "car_interfaces/GpsImuInterface.h"
#include "lidar_camera_det_type.h"

class DataSubscriber
{
public:
    DataSubscriber();
    ~DataSubscriber();

    void start();
    void stop();

    cv::Mat GetReceivedRGBImage();
    pcl::PointCloud<pcl::PointXYZ> GetReceivedLidarPoints();
    SensorData GetCarOriData();
    LocationPose GetCarLocation();
    pcl::PointCloud<pcl::PointXYZ> GetReceivedLidar157Points();

private:
    // 同步回调函数
    void SynchronizedCallback(const sensor_msgs::ImageConstPtr& image_msg,
                             const sensor_msgs::PointCloud2ConstPtr& points_msg,
                             const nav_msgs::OdometryConstPtr& odom_msg);

    // 单独的回调函数
    void ImageCallback(const sensor_msgs::ImageConstPtr& image_msg);
    void LidarCallback(const sensor_msgs::PointCloud2ConstPtr& points_msg);
    void OdomCallback(const nav_msgs::OdometryConstPtr& odom_msg);

    void FyStateCallBack(const std_msgs::Float64::ConstPtr& msg);
    void UpDownStateCallBack(const std_msgs::Float64::ConstPtr& msg);
    void Lidar157CallBack(const sensor_msgs::PointCloud2ConstPtr& msg);

    // ROS NodeHandle
    ros::NodeHandle nh_;

    // Message Filters Subscribers
    std::shared_ptr<message_filters::Subscriber<sensor_msgs::Image>> rgb_image_sub_;
    std::shared_ptr<message_filters::Subscriber<sensor_msgs::PointCloud2>> lslidar_points_sub_;
    std::shared_ptr<message_filters::Subscriber<nav_msgs::Odometry>> odom_sub_;

    // Synchronizer
    typedef message_filters::sync_policies::ApproximateTime<sensor_msgs::Image, sensor_msgs::PointCloud2, nav_msgs::Odometry> MySyncPolicy;
    std::shared_ptr<message_filters::Synchronizer<MySyncPolicy>> sync_;


    // 单独的Subscribers
    ros::Subscriber rgb_image_single_sub_;
    ros::Subscriber lslidar_points_single_sub_;
    ros::Subscriber odom_single_sub_;
    ros::Subscriber fy_state_sub_;
    ros::Subscriber updown_state_sub_;
    ros::Subscriber lidar_157_sub_;

    // 数据存储
    cv::Mat received_rgb_image_;
    pcl::PointCloud<pcl::PointXYZ> lidar_points_cloud_;
    SensorData car_ori_data_;
    LocationPose location_;
    pcl::PointCloud<pcl::PointXYZ> lidar_157_points_cloud_;

    // 线程与同步
    std::thread subscriber_thread_;
    std::mutex mutex_;
    bool running_;

    // 辅助函数
    void run();
};

#endif // DATA_SUBSCRIBER_H
