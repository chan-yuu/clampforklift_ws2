#ifndef HYBRID_A_STAR_HYBRID_A_STAR_FLOW_H
#define HYBRID_A_STAR_HYBRID_A_STAR_FLOW_H

#include "hybrid_a_star.h"
#include "costmap_subscriber.h"
#include "init_pose_subscriber.h"
#include "goal_pose_subscriber.h"
#include <nav_msgs/Path.h>
#include "PathSubscriber.h" // 确保包含新创建的订阅器类的头文件
#include <ros/ros.h>
#include <car_interfaces/TargetDetectionInterface.h>
#include <std_msgs/Int32.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/transform_broadcaster.h>
#include <geometry_msgs/TransformStamped.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2_ros/buffer.h>

#include <nav_msgs/Odometry.h>
#include "car_interfaces/GetTargetPose.h"
#include "car_interfaces/GetInitPose.h"
#include "car_interfaces/PlanTask.h"
#include <ros/ros.h>
#include <tf2/LinearMath/Transform.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf/transform_datatypes.h>  // 包含tf库的头文件
#include <geometry_msgs/Pose2D.h>
#include <nav_msgs/OccupancyGrid.h>


// 定位点的结构体
struct Point {
  double x;
  double y;
  double yaw;
};

struct EgoContent
{
    double x;    // 车辆的x坐标
    double y;    // 车辆的y坐标
    double yaw;  // 车辆的朝向角 yaw
};

class HybridAStarFlow {
public:
    HybridAStarFlow() = default;

    explicit HybridAStarFlow(ros::NodeHandle &nh);

    void Run();

    void PublishPathAndTransform();

private:
    void InitPoseData();

    void ReadData();

    void MainThread();

    bool is_car_loc();

    bool HasStartPose();

    bool HasGoalPose();

    void PublishPath(const VectorVec3d &path);

    void PublishSearchedTree(const VectorVec4d &searched_tree);

    void PublishVehiclePath(const VectorVec3d &path, double width,
                            double length, unsigned int vehicle_interval);
private:
    std::shared_ptr<HybridAStar> kinodynamic_astar_searcher_ptr_;
    std::shared_ptr<CostMapSubscriber> costmap_sub_ptr_;
    std::shared_ptr<InitPoseSubscriber2D> init_pose_sub_ptr_;
    std::shared_ptr<GoalPoseSubscriber2D> goal_pose_sub_ptr_;
    
    ros::Subscriber pallet_sub_;

    void cameraCameracallback(const car_interfaces::TargetDetectionInterface::ConstPtr& msg);
    ros::Publisher path_pub_;
    ros::Publisher searched_tree_pub_;
    ros::Publisher vehicle_path_pub_;
    ros::Publisher global_path_pub;
    ros::Publisher plan_flag;
    ros::Publisher marker_pub;

    std::deque<geometry_msgs::PoseWithCovarianceStampedPtr> init_pose_deque_;
    std::deque<geometry_msgs::PoseStampedPtr> goal_pose_deque_;
    std::deque<nav_msgs::OccupancyGridPtr> costmap_deque_;

    geometry_msgs::PoseWithCovarianceStampedPtr current_init_pose_ptr_;
    geometry_msgs::PoseStampedPtr current_goal_pose_ptr_;
    nav_msgs::OccupancyGridPtr current_costmap_ptr_;

    ros::Time timestamp_;

    ros::Subscriber location_sub_;
    ros::Subscriber global_path_sub_;
    void globalPathcallback(const nav_msgs::Path::ConstPtr& msg); 
    size_t findClosestPathPointIndex(const nav_msgs::Path& path, const Point& odom_pos_);
    double calculateDistance(const Point& p1, const Point& p2);
    size_t path_index_dis;

    ros::Subscriber path_sub_; // 订阅者
    bool path_received_; // 标识是否接收到路径
    bool received_location_;
    bool is_camera;
    double length_to_car;

    nav_msgs::Path received_path_;
    bool goal_received;
    VectorVec3d path;
    VectorVec4d path_tree;

    bool has_map_{};

    bool path_flag;
    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener tf_listener_;
    // tf_listener_(tf_buffer_);
    EgoContent ego_content;
    nav_msgs::Path global_path_;

    void publishEmptyPath(ros::Publisher& path_pub);
    Point current_position;
    ros::Subscriber odom_sub_, cotton_sub_;
    ros::Publisher global_path_pub_, local_path_pub_;
    bool have_odom_;
    bool received_camera_;
    // 数据锁
    std::mutex data_mutex_;
    // 进入局部任务当时的定位点记录：
    double local_x, local_y, local_yaw;
    bool global_path_process, local_path_process;
    void odometryCallback(const nav_msgs::Odometry::ConstPtr& msg);
    bool debug_mode;
    bool received_target_pose_, received_init_pose_;  // 新增标志位

};

#endif //HYBRID_A_STAR_HYBRID_A_STAR_FLOW_H
