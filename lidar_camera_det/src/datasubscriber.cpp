#include "datasubscriber.h"

DataSubscriber::DataSubscriber() 
    : running_(false)
{
    // 获取参数
    std::string rgb_image_topic_name;
    std::string lslidar_points_topic_name;
    std::string fy_state_topic_name;
    std::string updown_state_topic_name;
    std::string odom_topic_name;
    std::string lidar_157_topic_name;
    nh_.getParam("/sub_topic_name/rgb_image", rgb_image_topic_name);
    nh_.getParam("/sub_topic_name/points", lslidar_points_topic_name);
    nh_.getParam("/sub_topic_name/fy_state", fy_state_topic_name);
    nh_.getParam("/sub_topic_name/updown_state", updown_state_topic_name);
    nh_.getParam("/sub_topic_name/location", odom_topic_name);
    nh_.getParam("/sub_topic_name/points_157", lidar_157_topic_name);

    nh_.getParam("/sensor_data/pitch_trip", car_ori_data_.pitch_trip);
    nh_.getParam("/sensor_data/height_unit", car_ori_data_.height_unit);
    
    bool enable_sync_image_lidar_location;
    int sync_hz;
    nh_.getParam("/lidar_camera_pose_calculate/sync_image_lidar_location/enable", enable_sync_image_lidar_location);
    nh_.getParam("/lidar_camera_pose_calculate/sync_image_lidar_location/hz", sync_hz);

    if (enable_sync_image_lidar_location) 
    {
        rgb_image_sub_ = std::make_shared<message_filters::Subscriber<sensor_msgs::Image>>(nh_, rgb_image_topic_name, 1);
        lslidar_points_sub_ = std::make_shared<message_filters::Subscriber<sensor_msgs::PointCloud2>>(nh_, lslidar_points_topic_name, 1);
        odom_sub_ = std::make_shared<message_filters::Subscriber<nav_msgs::Odometry>>(nh_, odom_topic_name, 1);

        sync_ = std::make_shared<message_filters::Synchronizer<MySyncPolicy>>(MySyncPolicy(sync_hz), *rgb_image_sub_, *lslidar_points_sub_, *odom_sub_);
        sync_->registerCallback(boost::bind(&DataSubscriber::SynchronizedCallback, this, _1, _2, _3));
    } 
    else 
    {
        // 注册单独的回调
        rgb_image_single_sub_ = nh_.subscribe(rgb_image_topic_name, 1, &DataSubscriber::ImageCallback, this);
        lslidar_points_single_sub_ = nh_.subscribe(lslidar_points_topic_name, 1, &DataSubscriber::LidarCallback, this);
        odom_single_sub_ = nh_.subscribe(odom_topic_name, 1, &DataSubscriber::OdomCallback, this);
    }

    // 订阅单独的话题
    fy_state_sub_ = nh_.subscribe(fy_state_topic_name, 1, &DataSubscriber::FyStateCallBack, this);
    updown_state_sub_ = nh_.subscribe(updown_state_topic_name, 1, &DataSubscriber::UpDownStateCallBack, this);
    lidar_157_sub_ = nh_.subscribe(lidar_157_topic_name, 1, &DataSubscriber::Lidar157CallBack, this);

    // 初始化位置
    location_.heading = std::numeric_limits<double>::min();
}

DataSubscriber::~DataSubscriber()
{
    stop();
}

void DataSubscriber::start()
{
    running_ = true;
    subscriber_thread_ = std::thread(&DataSubscriber::run, this);
    std::cout << "Subscriber thread started!" << std::endl;
}

void DataSubscriber::stop()
{
    running_ = false;
    if (subscriber_thread_.joinable())
    {
        subscriber_thread_.join();
    }
}

void DataSubscriber::run()
{
    std::cout << "Ros Subscriber Thread running..." << std::endl;
    while (running_ && ros::ok())
    {
        ros::spinOnce();
        std::this_thread::sleep_for(std::chrono::milliseconds(10));  // 调整循环频率
    }
}

void DataSubscriber::SynchronizedCallback(const sensor_msgs::ImageConstPtr& image_msg,
                                         const sensor_msgs::PointCloud2ConstPtr& points_msg,
                                         const nav_msgs::OdometryConstPtr& odom_msg)
{
    std::lock_guard<std::mutex> lock(mutex_);

    // 处理RGB图像
    try
    {
        received_rgb_image_ = cv_bridge::toCvCopy(image_msg, sensor_msgs::image_encodings::BGR8)->image;
    }
    catch (cv_bridge::Exception& e)
    {
        ROS_ERROR("cv_bridge exception: %s", e.what());
        return;
    }

    ROS_INFO("Synchronized Image Timestamp: %ld.%09ld", image_msg->header.stamp.sec, image_msg->header.stamp.nsec);

    // 处理点云数据
    pcl::fromROSMsg(*points_msg, lidar_points_cloud_);
    ROS_INFO("Synchronized Lidar Timestamp: %ld.%09ld", points_msg->header.stamp.sec, points_msg->header.stamp.nsec);

    // 处理里程计数据
    double x = odom_msg->pose.pose.orientation.x;
    double y = odom_msg->pose.pose.orientation.y;
    double z = odom_msg->pose.pose.orientation.z;
    double w = odom_msg->pose.pose.orientation.w;

    // 转换四元数为欧拉角（roll, pitch, yaw）
    double roll, pitch, yaw;
    tf::Quaternion q(x, y, z, w);
    tf::Matrix3x3 m(q);
    m.getRPY(roll, pitch, yaw);

    location_.heading = yaw;
    location_.pitch = pitch;
    location_.roll = roll;
    location_.x = odom_msg->pose.pose.position.x; 
    location_.y = odom_msg->pose.pose.position.y; 
    location_.z = odom_msg->pose.pose.position.z; 

    ROS_INFO("Synchronized Odom Timestamp: %ld.%09ld", odom_msg->header.stamp.sec, odom_msg->header.stamp.nsec);
}

void DataSubscriber::ImageCallback(const sensor_msgs::ImageConstPtr& image_msg)
{
    std::lock_guard<std::mutex> lock(mutex_);
    try
    {
        received_rgb_image_ = cv_bridge::toCvCopy(image_msg, sensor_msgs::image_encodings::BGR8)->image;
    }
    catch (cv_bridge::Exception& e)
    {
        ROS_ERROR("cv_bridge exception: %s", e.what());
    }
}

void DataSubscriber::LidarCallback(const sensor_msgs::PointCloud2ConstPtr& points_msg)
{
    std::lock_guard<std::mutex> lock(mutex_);
    pcl::fromROSMsg(*points_msg, lidar_points_cloud_);
}

void DataSubscriber::OdomCallback(const nav_msgs::OdometryConstPtr& odom_msg)
{
    std::lock_guard<std::mutex> lock(mutex_);

    double x = odom_msg->pose.pose.orientation.x;
    double y = odom_msg->pose.pose.orientation.y;
    double z = odom_msg->pose.pose.orientation.z;
    double w = odom_msg->pose.pose.orientation.w;

    double roll, pitch, yaw;
    tf::Quaternion q(x, y, z, w);
    tf::Matrix3x3 m(q);
    m.getRPY(roll, pitch, yaw);

    location_.heading = yaw;
    location_.pitch = pitch;
    location_.roll = roll;
    location_.x = odom_msg->pose.pose.position.x;
    location_.y = odom_msg->pose.pose.position.y;
    location_.z = odom_msg->pose.pose.position.z;
}

void DataSubscriber::FyStateCallBack(const std_msgs::Float64::ConstPtr& msg)
{
    std::lock_guard<std::mutex> lock(mutex_);
    car_ori_data_.pitch = msg->data;
    //ROS_INFO("Received fy_state: %f", msg->data);
}

void DataSubscriber::UpDownStateCallBack(const std_msgs::Float64::ConstPtr& msg)
{
    std::lock_guard<std::mutex> lock(mutex_);
    car_ori_data_.height = msg->data;
    //ROS_INFO("Received updown_state: %f", msg->data);
}

void DataSubscriber::Lidar157CallBack(const sensor_msgs::PointCloud2ConstPtr& msg)
{
    std::lock_guard<std::mutex> lock(mutex_);
    pcl::fromROSMsg(*msg, lidar_157_points_cloud_);
}

cv::Mat DataSubscriber::GetReceivedRGBImage()
{
    std::lock_guard<std::mutex> lock(mutex_);
    return received_rgb_image_.clone();  // 返回副本以避免数据竞争
}

pcl::PointCloud<pcl::PointXYZ> DataSubscriber::GetReceivedLidarPoints()
{
    std::lock_guard<std::mutex> lock(mutex_);
    return lidar_points_cloud_;
}

SensorData DataSubscriber::GetCarOriData()
{
    std::lock_guard<std::mutex> lock(mutex_);
    return car_ori_data_;
}

LocationPose DataSubscriber::GetCarLocation()
{
    std::lock_guard<std::mutex> lock(mutex_);
    return location_;
}

pcl::PointCloud<pcl::PointXYZ> DataSubscriber::GetReceivedLidar157Points()
{
    std::lock_guard<std::mutex> lock(mutex_);
    return lidar_157_points_cloud_;
}