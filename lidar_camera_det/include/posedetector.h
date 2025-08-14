#ifndef PoseDetector_H
#define PoseDetector_H

#include <iostream>
#include <chrono>
#include <cmath>
#include <fstream>
#include <boost/filesystem.hpp>
#include <thread>

#include <nodelet/nodelet.h>
#include <pluginlib/class_list_macros.h>
#include <ros/ros.h>
#include <ros/package.h>
#include <ros/spinner.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h> 
#include <geometry_msgs/TransformStamped.h>
#include <geometry_msgs/PointStamped.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2/LinearMath/Transform.h>
#include <visualization_msgs/Marker.h>



#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>
#include <pcl_ros/point_cloud.h>

#include <pcl/search/search.h>
#include <pcl/search/kdtree.h>

#include <pcl/features/normal_3d.h>
#include <pcl/features/moment_of_inertia_estimation.h>
#include <pcl/features/boundary.h>

#include <pcl/common/transforms.h> 
#include <pcl/common/centroid.h>
#include <pcl/common/common.h>
#include <pcl/filters/passthrough.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/extract_indices.h>

#include <pcl/segmentation/sac_segmentation.h>
#include <pcl/segmentation/extract_clusters.h>


#include <Eigen/Dense>
#include <Eigen/Core>

#include <opencv2/opencv.hpp>
#include <opencv2/core/eigen.hpp>

#include "lidar_camera_det_type.h"


#include "car_interfaces/Object.h"
#include "car_interfaces/TargetDetectionInterface.h"
#include "car_interfaces/CameraTask.h"
#include "car_interfaces/BalesNumInCamera.h"
#include "car_interfaces/FusionDetTask.h"


class DataSubscriber;
class PatchWork;
class YoloDetector;
namespace lidar_camera_det 
{
class PoseDetector : public nodelet::Nodelet
{
public:
    explicit PoseDetector();
    ~PoseDetector();

    
private:
    virtual void onInit();
    void Init();
    void Run();

    cv::Point3d ExtractCorrectCameraExtrinsicParams(const cv::Mat& rotationMatrix); 

    /*********************************************************************************/
    //PCL Det
    void FilterProcess(const pcl::PointCloud<pcl::PointXYZ>::Ptr input, const std::string frame_id);

    void VoxelGridFilter(const pcl::PointCloud<pcl::PointXYZ>::Ptr input,  \
                        pcl::PointCloud<pcl::PointXYZ>::Ptr output, \
                        const VoxelGridParameters& params);

    void PassThroughFilter(const pcl::PointCloud<pcl::PointXYZ>::Ptr input, \
                            pcl::PointCloud<pcl::PointXYZ>::Ptr output, \
                            const PassThroughParameters& params);

    pcl::ModelCoefficients RansacPlaneSegementation(const pcl::PointCloud<pcl::PointXYZ>::Ptr input, \
                                                    pcl::PointCloud<pcl::PointXYZ>::Ptr output, \
                                                    pcl::PointCloud<pcl::PointXYZ>::Ptr output_noground, \
                                                    const double ground_filter_d);

    void EuclideanClusterExtraction(const pcl::PointCloud<pcl::PointXYZ>::Ptr input, \
                                    std::vector<pcl::PointCloud<pcl::PointXYZ>::Ptr>& segment_clouds, \
                                    const EuclideanClusterParams params);

    pcl::ModelCoefficients RansacPlaneSegementation(const pcl::PointCloud<pcl::PointXYZ>::Ptr input, \
                                                pcl::PointCloud<pcl::PointXYZ>::Ptr output, \
                                                const double ground_filter_d);

    void BoundaryExtratction(const pcl::PointCloud<pcl::PointXYZ>::Ptr input, \
                             pcl::PointCloud<pcl::PointXYZ>::Ptr output, \
                             const BoundaryExtratctionParams params);

    void SegmentByXAxis(pcl::PointCloud<pcl::PointXYZ>::Ptr input_cloud, 
                        std::vector<pcl::PointCloud<pcl::PointXYZ>::Ptr>& segmented_clouds, 
                        float threshold); 

    template<typename PointT>
    void PublishCloudRosMessage(const ros::Publisher pub, const typename pcl::PointCloud<PointT>::Ptr cloud, \
                                const std::string frame_id = "velo_link");
    void PublishMarker(const ros::Publisher pub, const TargetNode target, const tf2::Quaternion q, \
                        const cv::Point3d size, const cv::Point3d color, const unsigned int type, \
                        const std::string ns);
    Eigen::Vector3d ComputerDirectionVector(const std::vector<Eigen::Vector3d>& points);
    Eigen::Vector3d ComputerDirectionVector(const pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud, \
                                            const double tolerance, \
                                            const LocationPose loaction, \
                                            bool map_coor = true);
    tf2::Quaternion ComputeQuaternionFromNormal(const Eigen::Vector3d& normal_vector);

    static float ObjectDistanceToOrigin(const car_interfaces::Object& obj);

    static bool CompareByVector4fY(const Eigen::Vector4f& a, const Eigen::Vector4f& b);
    static bool CompareByVector4fZ(const Eigen::Vector4f& a, const Eigen::Vector4f& b);
    static bool CompareByZDescending(const pcl::PointXYZ& a, const pcl::PointXYZ& b);

    SensorData ProcessSensorData(const SensorData fork_head_sensor_data);
    Eigen::Affine3d EigenMatrixCombinedWithSensorData(const Eigen::Affine3d basic_eigen_matrix, const SensorData sensor_data);
    Eigen::Affine3d TfTransformToEigen(const geometry_msgs::TransformStamped& transformStamped);
    void PrintTransformStamped(const geometry_msgs::TransformStamped& transformStamped);  
    Eigen::Affine3d GetTransformationMatrixFromMap(const std::map<std::string, Eigen::Affine3d> map, const std::string& frame_id); 
    bool ListenTFFindLatestTransformationMatrx(const tf2_ros::Buffer& tf_buffer, \
                                                const std::string target, \
                                                const std::string source, \
                                                Eigen::Affine3d& matrix);
    /*********************************************************************************/

    bool HandleCameraTaskCallBack(car_interfaces::CameraTask::Request &req, car_interfaces::CameraTask::Response &res);

    void PubCameraLidarTf();
private:
    /**********************************************************/
    bool running_;
    std::thread main_thread_;
    std::thread tf_pub_thread_;

    ros::NodeHandle nh_;
    ros::Publisher rgb_image_pub_;
    ros::Publisher undistorted_rgb_image_pub_;
    ros::Publisher yolo_det_pub_;
    ros::Publisher deepsort_det_pub_;
    ros::Publisher pose_det_pub_;
    ros::Publisher target_marker_pub_;

    ros::Publisher lidar157_segment_pub_;
    ros::Publisher lidar157_slice_pub_;
    ros::Publisher lslidar_to_map_pub_;


    ros::ServiceServer camera_task_service_;
    ros::ServiceClient bales_in_camera_client_; 
    ros::ServiceClient fusion_pose_task_client_; 

    ros::Publisher cast_image_pub_;
    ros::Publisher lidar_to_depth_imgae_pub_;
    ros::Publisher pcl_pub_;
    ros::Publisher vox_pub_;
    ros::Publisher pass_x_pub_;
    ros::Publisher pass_y_pub_;
    ros::Publisher pass_z_pub_;
    ros::Publisher ground_pub_;
    ros::Publisher unground_pub_;
    ros::Publisher lslidar_to_rslidar_pub_;
    ros::Publisher lslidar_to_front_axle_pub_;
    ros::Publisher target_plane_norm_vector_pub_;
    ros::Publisher plane_pub_;
    

    tf2_ros::TransformBroadcaster tf2_broadcaster_;
    std::string frame_id_;
    std::map<std::string, Eigen::Affine3d> map_frame_id_eigen_matrix_;

    DataSubscriber* data_subscriber_;

    TargetSizeParameters target_size_params_;
    BindToleranceParams bind_tolerance_params_;
    StackToleranceParams stack_tolerance_params_;
    double target_offset_distance_in_front_axle_;
    double target_offset_y_in_front_axle_;
    int omp_threads_num_;
    int8_t algorithm_state_;
    bool debug_mode_;
    bool sim_mode_;
    int algorithm_hz_;
    int calculate_pose_time_sleep_;
    bool architecture_arm64_;
    int rbg_image_data_subscribe_mode_;

    bool enable_yolo_;
    bool enable_deepsort_;
    AlgorithmEnableParams lidar_camera_enable_params_;
    AlgorithmEnableParams lidar_rect_enable_params_;
    int lidar157_det_type_;

    bool enable_bales_num_call_once_;
    bool enable_fusion_det_task_call_once_;
    bool enable_four_bales_catch_task_call_once_;
    // front_axle 坐标系
    double min_detect_distance_;
    double max_bind_distance_;
    car_interfaces::TargetDetectionInterface msg_previous_frame_;
    /**********************************************************/
    //相机硬件连接
    cv::VideoCapture  video_capture_;
    //相机内参
    CameraIntrinsicParameters camera_intrinsic_params_;
    //相机内参矩阵
    cv::Mat camera_intrinsic_matrix_mat_; 
    Eigen::Matrix3d camera_intrinsic_matrix_eigen_;
    //相机畸变矩阵
    cv::Mat camera_dist_coeffs_mat_;
    cv::Mat undistorted_map1;
    cv::Mat undistorted_map2;
    /**********************************************************/
    //雷达内参
    LidarParameters lidar_params_;
    Eigen::Affine3d lslidar_to_rslidar_transformation_matrix_;
    Eigen::Affine3d lidar_to_camera_transformation_matrix_;
    Eigen::Affine3d camera_to_rslidar_transformation_matrix_;
    Eigen::Affine3d lidar_to_velo_transformation_matrix_;

    Eigen::Affine3d lidar157_to_rslidar_transformation_matrix_;
    /**********************************************************/
    
    /**********************************************************/
    //Yolov8 Det
    cv::Mat received_rgb_image_;
    YoloDetector* yolo_detector_;
    /**********************************************************/

    /**********************************************************/
    //PCL Det
    VoxelGridParameters lc_voxegrid_params_;
    PassThroughParameters ls_passthrought_x_param_;
    PassThroughParameters ls_passthrought_y_param_;
    PassThroughParameters ls_passthrought_z_param_;
    double lc_ground_filter_d_; 

     
    VoxelGridParameters lidar157_voxegrid_params_;
    PassThroughParameters lidar157_passthrought_x_param_;
    PassThroughParameters lidar157_passthrought_y_param_;
    PassThroughParameters lidar157_passthrought_z_param_;
    PassThroughParameters lidar157_passthrought_groud_param_;
    double lidar157_passthrough_z_ground_tolerance_;
    PatchWork* patch_work_;
    EuclideanClusterParams lidar157_euclidean_cluster_param_;
    double lidar157_ground_filter_d_; 
    BoundaryExtratctionParams lidar157_boundary_extraction_param_;
    FilterSegmentCloudParams filter_segment_cloud_param_;
    double lidar157_cut_x_length_;
    
    /**********************************************************/

    /**********************************************************/
    std::ofstream csv_file_;
    /**********************************************************/
};
}
#endif //PoseDetector_H
