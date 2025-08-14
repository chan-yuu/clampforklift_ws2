#include "hybrid_a_star/hybrid_a_star_flow.h"
#include <nav_msgs/Path.h>
#include <visualization_msgs/Marker.h>
#include <visualization_msgs/MarkerArray.h>
#include <tf/transform_datatypes.h>
#include <tf/transform_broadcaster.h>
#include <thread>
#include <std_msgs/Int32.h>


__attribute__((unused)) double Mod2Pi(const double &x) {
// double Mod2Pi(const double &x) {
    double v = fmod(x, 2 * M_PI);

    if (v < -M_PI) {
        v += 2.0 * M_PI;
    } else if (v > M_PI) {
        v -= 2.0 * M_PI;
    }
    return v;
}

HybridAStarFlow::HybridAStarFlow(ros::NodeHandle &nh): tf_listener_(tf_buffer_) {
    // 修改1.1：调整参数，加入车辆参数来控制生成rs曲线
    double steering_angle = nh.param("planner/steering_angle", 10);
    int steering_angle_discrete_num = nh.param("planner/steering_angle_discrete_num", 1);
    double wheel_base = nh.param("planner/wheel_base", 1.0);
    double segment_length = nh.param("planner/segment_length", 1.6);
    int segment_length_discrete_num = nh.param("planner/segment_length_discrete_num", 8);
    double steering_penalty = nh.param("planner/steering_penalty", 1.05);
    double steering_change_penalty = nh.param("planner/steering_change_penalty", 1.5);
    double reversing_penalty = nh.param("planner/reversing_penalty", 2.0);
    double shot_distance = nh.param("planner/shot_distance", 5.0);
    double angle_penalty=nh.param("planner/angle_penalty", 1);
    // 修改1.2：加入车辆的参数
    double vehicle_length = nh.param("planner/vhicle_length", 2);
    double vehicle_width = nh.param("planner/vihcle_width", 1);
    double vehicle_rear_axle_to_tailstock = nh.param("planner/vehicle_rear_axle_to_tailstock", 0.3);


    kinodynamic_astar_searcher_ptr_ = std::make_shared<HybridAStar>(
            steering_angle, steering_angle_discrete_num, segment_length, segment_length_discrete_num, wheel_base,
            steering_penalty, reversing_penalty, steering_change_penalty, angle_penalty,shot_distance, vehicle_length, vehicle_width, vehicle_rear_axle_to_tailstock
    );

    // 使用局部地图：
    costmap_sub_ptr_ = std::make_shared<CostMapSubscriber>(nh, "/local_map", 1);
    // 全局路径：
    global_path_sub_ = nh.subscribe("/global_path", 1, &HybridAStarFlow::globalPathcallback, this); // 同上
    // 发布局部轨迹
    local_path_pub_ = nh.advertise<nav_msgs::Path>("local_path", 1);
    
    // 定位
    odom_sub_ = nh.subscribe("/dis_odom", 1, &HybridAStarFlow::odometryCallback, this);

    // 最后发布的轨迹
    path_pub_ = nh.advertise<nav_msgs::Path>("searched_path", 1);
    has_map_ = false;  // 进入地图的标志位
    have_odom_=false;
    received_target_pose_ =false;
    received_init_pose_ = false;
    path_index_dis = 0;
}


void HybridAStarFlow::publishEmptyPath(ros::Publisher& path_pub) {
  nav_msgs::Path path;
  path.header.frame_id = "map";  // 设置路径的参考坐标系
  path.header.stamp = ros::Time::now();  // 设置时间戳
  // 发布空路径
  path_pub.publish(path);
}

void HybridAStarFlow::globalPathcallback(const nav_msgs::Path::ConstPtr& msg) 
{
    std::lock_guard<std::mutex> lock(data_mutex_);
    // have_global_traj_ = true;
    global_path_ = *msg;
    // traj_len = static_cast<int>(global_path_.poses.size());
}

// 计算两点之间的欧氏距离
double HybridAStarFlow::calculateDistance(const Point& p1, const Point& p2) 
{
  return std::sqrt((p1.x - p2.x) * (p1.x - p2.x) + (p1.y - p2.y) * (p1.y - p2.y));
}

// 已经找到map的最近索引之后，查找指定路径中最近的路径点的索引 
size_t HybridAStarFlow::findClosestPathPointIndex(const nav_msgs::Path& path, const Point& odom_pos_) 
{
    double min_distance = std::numeric_limits<double>::max();
    size_t closest_path_index = 0;

    for (size_t path_index = 0; path_index < path.poses.size(); ++path_index) {
        // 获取路径点的位置
        double path_x = path.poses[path_index].pose.position.x;
        double path_y = path.poses[path_index].pose.position.y;
        double path_yaw = 0.0; // 不需要考虑yaw角
        Point current_point = {path_x, path_y, path_yaw};
        double distance = calculateDistance(odom_pos_, current_point);

        if (distance < min_distance) 
        {
            min_distance = distance;
            closest_path_index = path_index;
        }
    }
    return closest_path_index;
}


// 定位回调
void HybridAStarFlow::odometryCallback(const nav_msgs::Odometry::ConstPtr& msg) 
{
    std::lock_guard<std::mutex> lock(data_mutex_);

    // 从四元数提取航向角
    tf::Quaternion q(
        msg->pose.pose.orientation.x,
        msg->pose.pose.orientation.y,
        msg->pose.pose.orientation.z,
        msg->pose.pose.orientation.w);
    tf::Matrix3x3 m(q);
    double roll, pitch, yaw;
    m.getRPY(roll, pitch, yaw);
    // current_speed_ = msg->twist.twist.linear.x;
    have_odom_ = true;

    current_position.x = msg->pose.pose.position.x;
    current_position.y = msg->pose.pose.position.y;
    current_position.yaw = yaw;

    if (global_path_.poses.size()>1){
        size_t closest_index_dis = findClosestPathPointIndex(global_path_, current_position);
        path_index_dis = closest_index_dis;
    }

}

void HybridAStarFlow::Run() {
    ros::Time start_time = ros::Time::now();
    static int count = 0; // 定义一个静态计数器
    const int print_interval = 10; // 设置打印间隔
    if (!have_odom_ || global_path_.poses.size()<1)
    {
        ROS_INFO_ONCE("\033[1;31m Wait Odom & Path ");
        return;
    }

    // ReadData();
    costmap_sub_ptr_->ParseData(costmap_deque_);

    if (costmap_deque_.empty()){
        return;
    }

    current_costmap_ptr_ = costmap_deque_.front();
    costmap_deque_.pop_front();

    const double map_resolution = static_cast<float>(current_costmap_ptr_->info.resolution);
    kinodynamic_astar_searcher_ptr_->Init(
            current_costmap_ptr_->info.origin.position.x,
            1.0 * current_costmap_ptr_->info.width * current_costmap_ptr_->info.resolution,
            current_costmap_ptr_->info.origin.position.y,
            1.0 * current_costmap_ptr_->info.height * current_costmap_ptr_->info.resolution,
            1.0,
            map_resolution
    );

    std::cout << "map_resolution: " << map_resolution << std::endl;
    std::cout << "x" << current_costmap_ptr_->info.origin.position.x << std::endl;
    std::cout << "y" << current_costmap_ptr_->info.origin.position.y << std::endl;
    std::cout << "width" << current_costmap_ptr_->info.width << std::endl;
    std::cout << "height" << current_costmap_ptr_->info.height << std::endl;
    std::cout << "resolution" << current_costmap_ptr_->info.resolution << std::endl;

    unsigned int map_w = std::floor(current_costmap_ptr_->info.width);
    unsigned int map_h = std::floor(current_costmap_ptr_->info.height);

    std::cout << "map_w: " << map_w << std::endl;
    std::cout << "map_h: " << map_h << std::endl;


    for (unsigned int w = 0; w < map_w; ++w) {
        for (unsigned int h = 0; h < map_h; ++h) {
            if (current_costmap_ptr_->data[h * current_costmap_ptr_->info.width + w]){
                kinodynamic_astar_searcher_ptr_->SetObstacle(w, h);
            }
            else{
                kinodynamic_astar_searcher_ptr_->SetFree(w, h);
            }
        }
    }
    costmap_deque_.clear();

    {
        double pallet_heading = 0.0;
        double pallet_x = 0.0;
        double pallet_y = 0.0;
        double roll, pitch;

        if (global_path_.poses.size() >= path_index_dis + 50) {
            geometry_msgs::PoseStamped pose_30 = global_path_.poses[path_index_dis + 49];
            pallet_x = pose_30.pose.position.x;
            pallet_y = pose_30.pose.position.y;

            tf::Quaternion q(
                pose_30.pose.orientation.x,
                pose_30.pose.orientation.y,
                pose_30.pose.orientation.z,
                pose_30.pose.orientation.w);
            tf::Matrix3x3(q).getRPY(roll, pitch, pallet_heading);
        } else {
            geometry_msgs::PoseStamped pose_30 = global_path_.poses[path_index_dis];
            pallet_x = pose_30.pose.position.x;
            pallet_y = pose_30.pose.position.y;

            tf::Quaternion q(
                pose_30.pose.orientation.x,
                pose_30.pose.orientation.y,
                pose_30.pose.orientation.z,
                pose_30.pose.orientation.w);
            tf::Matrix3x3(q).getRPY(roll, pitch, pallet_heading);
        }

        Vec3d start_state = Vec3d(current_position.x, current_position.y, current_position.yaw);
        Vec3d goal_state = Vec3d(pallet_x, pallet_y, pallet_heading);

        // ROS_INFO_STREAM("\033[1;32m Cotton: "<<pallet_x<<"\t"<<pallet_y<<"\t"<<pallet_heading*180/M_PI);
        // ROS_INFO_STREAM("\033[1;32m vehicle: "<<current_position.x<<"\t"<<current_position.y<<"\t"<<current_position.yaw*180/M_PI);

        // find path:
        if (kinodynamic_astar_searcher_ptr_->Search(start_state, goal_state)) 
        {
            VectorVec3d current_path = kinodynamic_astar_searcher_ptr_->GetPath();
            VectorVec4d current_path_tree = kinodynamic_astar_searcher_ptr_->GetSearchedTree();
            path_tree.insert(path_tree.end(), current_path_tree.begin(), current_path_tree.end());
            path.insert(path.end(), current_path.begin(), current_path.end());
            
            if(path.size()>1 && path_tree.size()>1)
            {
                // PublishPath(path);
                nav_msgs::Path nav_path;
                geometry_msgs::PoseStamped pose_stamped;
                for (const auto &pose: path)
                {
                    pose_stamped.header.frame_id = "map";
                    pose_stamped.pose.position.x = pose.x();
                    pose_stamped.pose.position.y = pose.y();

                    pose_stamped.pose.position.z = 0.0;
                    pose_stamped.pose.orientation = tf::createQuaternionMsgFromYaw(pose.z());
                    // 打印Yaw角度（回转四元数到Yaw）
                    tf::Quaternion quaternion;
                    tf::quaternionMsgToTF(pose_stamped.pose.orientation, quaternion);
                    double roll, pitch, yaw;
                    tf::Matrix3x3(quaternion).getRPY(roll, pitch, yaw); // 提取roll, pitch, yaw
                    nav_path.poses.emplace_back(pose_stamped);
                }
                nav_path.header.frame_id = "map";
                nav_path.header.stamp = ros::Time::now();
                local_path_pub_.publish(nav_path);
            }
            else
            {
                path.clear();
                path_tree.clear();
                ROS_INFO("\033[1;32m <----------------search failed---------------> 033[0m\n");
            }
        }
        else
        {
            // 如果目标点是障碍物，那么停车（发布停障信号）
            std::cout<<"pass"<<std::endl;
        }

        kinodynamic_astar_searcher_ptr_->Reset();
        path.clear();
        path_tree.clear();
        ros::Time end_time = ros::Time::now();
        ros::Duration exec_time = end_time - start_time;  // 计算执行时间
        // 定次数打印，防止刷屏
        count++;
        if (count >= print_interval)
        {
            ROS_INFO_STREAM("Execution time: " << exec_time.toSec() << " seconds");
            ROS_INFO_STREAM("------------------");
            count = 0; // 重置计数器
        }
    }


}

void HybridAStarFlow::ReadData() 
{
    costmap_sub_ptr_->ParseData(costmap_deque_);
}

void HybridAStarFlow::InitPoseData() 
{
    current_init_pose_ptr_ = init_pose_deque_.front();
    init_pose_deque_.pop_front();

    current_goal_pose_ptr_ = goal_pose_deque_.front();
    goal_pose_deque_.pop_front();
}

bool HybridAStarFlow::HasGoalPose() 
{
    return !goal_pose_deque_.empty();
}

bool HybridAStarFlow::HasStartPose() 
{
    return !init_pose_deque_.empty();
}

double calcHeading(double x1, double y1, double x2, double y2) 
{
    double dx = x2 - x1;
    double dy = y2 - y1;
    return atan2(dy, dx);
}

void HybridAStarFlow::PublishPath(const VectorVec3d &path) {
    nav_msgs::Path nav_path;
    geometry_msgs::PoseStamped pose_stamped;
    for (const auto &pose: path) {
        pose_stamped.header.frame_id = "map";
        pose_stamped.pose.position.x = pose.x();
        pose_stamped.pose.position.y = pose.y();
        pose_stamped.pose.position.z = 0.0;
        pose_stamped.pose.orientation = tf::createQuaternionMsgFromYaw(pose.z());
    // 打印Yaw角度（回转四元数到Yaw）
    tf::Quaternion quaternion;
    tf::quaternionMsgToTF(pose_stamped.pose.orientation, quaternion);
    nav_path.poses.emplace_back(pose_stamped);
    }
    nav_path.header.frame_id = "map";
    nav_path.header.stamp = ros::Time::now();
    path_pub_.publish(nav_path);
}
