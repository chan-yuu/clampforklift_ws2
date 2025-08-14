#ifndef PATH_GENERATE_LINE_H
#define PATH_GENERATE_LINE_H

#include <ros/ros.h>
#include <geometry_msgs/Point.h>
#include <std_msgs/Float64.h>
#include <car_interfaces/Yolov5DetectionInterface.h>
#include <car_interfaces/PathSpeedCtrlInterface.h>
#include <car_interfaces/GpsImuInterface.h>
#include <car_interfaces/Pointplan.h>
#include <car_interfaces/Pathplan.h>
#include <car_interfaces/RoadList.h>
#include <nav_msgs/Path.h>
#include <vector>
#include <cmath>
#include "hybrid_a_star/hybrid_a_star_flow.h"
#include <std_msgs/Int32.h>
#include <ros/ros.h>
// #include <visualization_msgs/Marker.h>
#include <geometry_msgs/Point.h>
// #include <tf/transform_datatypes.h>
#include <cmath>
#include <visualization_msgs/Marker.h>
#include <visualization_msgs/MarkerArray.h>

// 结构体用于存储点的坐标
struct Point {
    double x;
    double y;
};

class PathGenerate
{
private:
    ros::NodeHandle nh_;
    ros::Subscriber sub_;
    ros::Subscriber sub_l;
    ros::Publisher global_path_pub;
    ros::Publisher path_pub_;
    ros::Publisher marker_pub;

    car_interfaces::Yolov5DetectionInterface CameraContent;
    car_interfaces::GpsImuInterface EgoContent;
    bool flag_callback;
    bool is_first;
    ros::Time timestamp_;

    double dis_forward ;
    double dis_backward;
    double dis_interval;
    bool flag_cam;
    bool flag_loc;

    double yaw;
    double pallet_x;
    double pallet_y;
    double pallet_heading;


public:
    PathGenerate();
    ~PathGenerate();

    void cameraDataCallback(const car_interfaces::Yolov5DetectionInterface::ConstPtr& msg);
    void locationDataCallback(const car_interfaces::GpsImuInterface::ConstPtr& msg);
    void Run();
    std::vector<Point> generatePath(double pallet_x, double pallet_y, double pallet_heading, double dis_forward, double dis_backward, double dis_interval);
    // void PublishPath(const std::vector<Point> &path);
    void PublishPath(const std::vector<Point> &path, double pallet_heading);

};

#endif // PATH_GENERATE_LINE_H
