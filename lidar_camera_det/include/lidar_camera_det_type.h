#pragma once
#include <iostream>
#include <string>
#include <opencv2/core/types.hpp>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>


enum ModelType:int
{
    YOLOV5   = 0x0101,    /** yolov5 */
    YOLOV8   = 0x0102,    /** yolov8 */
};

enum TaskType:int
{
    CLOSE   = 0,   
    GLOBALTASK   = 1, 
    LOCALTASK = 2,
    FOURBALESCATCHTASK = 3,   
};
  
struct CvDetection
{
    int class_id;
    int track_id;
    float score;
    cv::Rect2d rect;
    CvDetection() : class_id(-1), track_id(-1), score(0.0), rect(cv::Rect()) {}
};

struct TargetNode
{
    CvDetection yolo_result;
    bool is_bind; //处理同一个棉包 正侧面相邻的情况
    double width;
    double height;
    double length;
    cv::Point3d pose;
    cv::Point3d local_pose;
    double distance;
    cv::Point3d angle;
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud;
    TargetNode() : yolo_result(CvDetection()) , is_bind(false) 
        , width(0.0) , height(0.0) , length(0.0) 
        , pose(cv::Point3d(0, 0.0, 0.0)) , angle(cv::Point3d(0.0, 0.0, 0.0)) 
        , cloud(new pcl::PointCloud<pcl::PointXYZ>) {}
};

struct FusionPoint
{
    // xyz 为矫正后相机坐标下 
    // u,v 为像素坐标系下
    double x;
    double y;
    double u;
    double v;
    double z;
    FusionPoint(double x, double y, double u, double v, double z)
        : x(x), y(y), u(u), v(v), z(z){}
};

struct BindToleranceParams
{
    double distance;
    double pitch;
    double roll;
    double yaw;
};

struct StackToleranceParams
{
    double x;
    double y;
    double z;
    double distance;
    double x_offset;
    double y_offset;
};

struct FilterSegmentCloudParams
{
    double min_x_pose;
    double min_y_length;
    double min_z_length;
    double cut_x_length;
    double cut_y_length;
    double segment_y_length;
    double segment_z_length;
    double segment_z_cond_length;
    double segement_y_tolerance;
    double segement_x_tolerance;
};

struct CameraIntrinsicParameters 
{
    double fx;
    double fy;
    double cx;
    double cy;
    double ra_distortion1;
    double ra_distortion2;
    double ra_distortion3;
    double tan_distortion1;
    double tan_distortion2;
};

struct LidarParameters 
{
    double pitch;
    bool pitch_rotate;
    double roll;
    bool roll_rotate;
    double yaw;
    bool yaw_rotate;
    double x;
    double y;
    double z;
};

struct TargetSizeParameters
{
    double length;
    double width;
    double height;
};

struct VoxelGridParameters
{
    double x;
    double y;
    double z;
};

struct PassThroughParameters
{
    std::string type;
    double min_d;
    double max_d;
    PassThroughParameters()
        : type(""), min_d(0), max_d(0){}
    PassThroughParameters(const std::string& s, double min, double max)
        : type(s), min_d(min), max_d(max){}
};

struct RegionGrowingParameters
{
    double min_cluster_size;
    double max_cluster_size;
    double number_of_neighbours;
    double smoothness_threshold;
    double curvature_threshold;
};

struct EuclideanClusterParams
{
    double tolerance;
    int min_size;
    int max_size;
};

struct BoundaryExtratctionParams
{
    double normal_search_radius;
    int search_point_num;
    double angle_tolerance;
};


struct LocationPose
{
    double x;
    double y;
    double z;
    double heading;
    double roll;
    double pitch;

    LocationPose()
        : x(0), y(0), z(0), heading(0), roll(0), pitch(0){}
    LocationPose(double x, double y, double z, double heading)
        : x(x), y(y), z(z), heading(heading){}
};

struct SensorData
{
    double pitch;
    double height;
    double pitch_trip;
    double height_unit;

    SensorData()
        : pitch(-10), height(0), pitch_trip(0), height_unit(0){}
    SensorData(double pitch, double height, double pitch_trip, double height_unit)
        : pitch(pitch), height(pitch), pitch_trip(pitch_trip), height_unit(height_unit){}
    
    // 重载==运算符
    bool operator==(const SensorData& other) const
    {
        return (pitch == other.pitch) &&
               (height == other.height) &&
               (pitch_trip == other.pitch_trip) &&
               (height_unit == other.height_unit);
    }
};

struct AlgorithmEnableParams
{
    bool enable;
    bool enable_cal;
    bool enable_filter;
    bool enable_write_csv;
    bool enable_radian;
    bool enable_map_coor;
    bool enable_bales_num_call;
};