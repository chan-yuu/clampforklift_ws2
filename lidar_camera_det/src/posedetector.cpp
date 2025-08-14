#include "posedetector.h"
#include "datasubscriber.h"

#include "patchwork.h"
#include "yolodetector.h"

#include <unistd.h>
#include <algorithm>
#include <omp.h>


using namespace lidar_camera_det;
PLUGINLIB_EXPORT_CLASS(lidar_camera_det::PoseDetector, nodelet::Nodelet)

int64_t gtm()
{
	struct timeval tm;
	gettimeofday(&tm, 0);
	int64_t re = (((int64_t)tm.tv_sec) * 1000 * 1000 + tm.tv_usec);
	return re;
}

PoseDetector:: PoseDetector()
{
    
}

PoseDetector::~PoseDetector()
{
    ros::shutdown();
    if (data_subscriber_)
    {
        data_subscriber_->stop();
        delete data_subscriber_;
        data_subscriber_=nullptr;
    }

    if(main_thread_.joinable())
    {
        main_thread_.join();  
    }

    running_ = false;

    if(tf_pub_thread_.joinable())
    {
        tf_pub_thread_.join();  
    }

    csv_file_.close();
}

void PoseDetector::onInit()
{
    Init();
}

void PoseDetector::Init(/*const std::string config_path*/)
{
    enable_fusion_det_task_call_once_ = false;
    enable_four_bales_catch_task_call_once_ = false;
    std::string yolo_engine_path;
    std::string yolo_engine_path_arm64;
    std::string deepsort_engine_path;
    std::string deepsort_engine_path_arm64;
    double yolo_score_minimum;
    ROS_INFO("Init Subscriber............");

    nh_.getParam("debug_mode", debug_mode_);
    nh_.getParam("sim_mode", sim_mode_);
    nh_.getParam("algorothm_hz", algorithm_hz_);
    nh_.getParam("calculate_pose_time_sleep", calculate_pose_time_sleep_);
    nh_.getParam("architecture_arm64", architecture_arm64_);
    nh_.getParam("omp_threads_num", omp_threads_num_);
    nh_.getParam("rbg_image_data_subscribe_mode", rbg_image_data_subscribe_mode_);
    nh_.getParam("yolo_engine_path", yolo_engine_path);
    nh_.getParam("yolo_engine_path_arm64", yolo_engine_path_arm64);
    nh_.getParam("deepsort_engine_path", deepsort_engine_path);
    nh_.getParam("deepsort_engine_path_arm64", deepsort_engine_path_arm64);
    nh_.getParam("/yolo_detect/enable_yolo",enable_yolo_);
    nh_.getParam("/yolo_detect/yolo_score_minimum",yolo_score_minimum);
    nh_.getParam("/yolo_detect/enable_deepsort",enable_deepsort_);

    std::string csv_file_name;
    nh_.getParam("/lidar_camera_pose_calculate/enable",lidar_camera_enable_params_.enable);
    nh_.getParam("/lidar_camera_pose_calculate/enbale_cal",lidar_camera_enable_params_.enable_cal);
    nh_.getParam("/lidar_camera_pose_calculate/filter/enable",lidar_camera_enable_params_.enable_filter);
    nh_.getParam("/lidar_camera_pose_calculate/csv_file_name",csv_file_name);
    nh_.getParam("/lidar_camera_pose_calculate/enable_write_csv",lidar_camera_enable_params_.enable_write_csv);
    nh_.getParam("/lidar_camera_pose_calculate/enable_radian",lidar_camera_enable_params_.enable_radian);
    nh_.getParam("/lidar_camera_pose_calculate/enable_map_coor", lidar_camera_enable_params_.enable_map_coor);
    nh_.getParam("/lidar_camera_pose_calculate/enable_bales_num_call", lidar_camera_enable_params_.enable_bales_num_call);
    nh_.getParam("/lidar_camera_pose_calculate/min_detect_distance",min_detect_distance_);

    
    nh_.getParam("/lidar_rect_calculate/enable",lidar_rect_enable_params_.enable);
    nh_.getParam("/lidar_rect_calculate/type",lidar157_det_type_);
    nh_.getParam("/lidar_rect_calculate/enbale_cal",lidar_rect_enable_params_.enable_cal);
    nh_.getParam("/lidar_rect_calculate/filter/enable",lidar_rect_enable_params_.enable_filter);
    nh_.getParam("/lidar_rect_calculate/enable_write_csv",lidar_rect_enable_params_.enable_write_csv);
    nh_.getParam("/lidar_rect_calculate/enable_radian",lidar_rect_enable_params_.enable_radian);
    nh_.getParam("/lidar_rect_calculate/enable_map_coor", lidar_rect_enable_params_.enable_map_coor);

    nh_.getParam("/target_size_params/length", target_size_params_.length);
    nh_.getParam("/target_size_params/width", target_size_params_.width);
    nh_.getParam("/target_size_params/height", target_size_params_.height);
    nh_.getParam("target_offset_distance", target_offset_distance_in_front_axle_);
    nh_.getParam("target_offset_front_axle_y_offset", target_offset_y_in_front_axle_);

    nh_.getParam("/target_bind_tolerance_params/distance", bind_tolerance_params_.distance);
    nh_.getParam("/target_bind_tolerance_params/pitch", bind_tolerance_params_.pitch);
    nh_.getParam("/target_bind_tolerance_params/roll", bind_tolerance_params_.roll);
    nh_.getParam("/target_bind_tolerance_params/yaw", bind_tolerance_params_.yaw);
    max_bind_distance_ = std::sqrt(std::pow(target_size_params_.length, 2) + \
                                    std::pow(target_size_params_.width, 2)) / 2.0 + \
                                    bind_tolerance_params_.distance;
    
    nh_.getParam("/target_stack_tolerance_params/x", stack_tolerance_params_.x);
    nh_.getParam("/target_stack_tolerance_params/y", stack_tolerance_params_.y);
    nh_.getParam("/target_stack_tolerance_params/z", stack_tolerance_params_.z);
    nh_.getParam("/target_stack_tolerance_params/distance", stack_tolerance_params_.distance);
    nh_.getParam("/target_stack_tolerance_params/x_offset", stack_tolerance_params_.x_offset);
    nh_.getParam("/target_stack_tolerance_params/y_offset", stack_tolerance_params_.y_offset);

    // 提取相机内参
    nh_.getParam("/camera_params/fx", camera_intrinsic_params_.fx);
    nh_.getParam("/camera_params/fy", camera_intrinsic_params_.fy);
    nh_.getParam("/camera_params/cx", camera_intrinsic_params_.cx);
    nh_.getParam("/camera_params/cy", camera_intrinsic_params_.cy);
    nh_.getParam("/camera_params/ra_distortion1", camera_intrinsic_params_.ra_distortion1);
    nh_.getParam("/camera_params/ra_distortion2", camera_intrinsic_params_.ra_distortion2);
    nh_.getParam("/camera_params/tan_distortion1", camera_intrinsic_params_.tan_distortion1);
    nh_.getParam("/camera_params/tan_distortion2", camera_intrinsic_params_.tan_distortion2);


    camera_intrinsic_matrix_mat_ = (cv::Mat_<double>(3, 3) <<
    camera_intrinsic_params_.fx, 0, camera_intrinsic_params_.cx,
    0, camera_intrinsic_params_.fy, camera_intrinsic_params_.cy,
    0, 0, 1);
 
    camera_intrinsic_matrix_eigen_<< camera_intrinsic_params_.fx, 0, camera_intrinsic_params_.cx,
    0, camera_intrinsic_params_.fy, camera_intrinsic_params_.cy,
    0, 0, 1;

    camera_dist_coeffs_mat_ = (cv::Mat_<double>(1, 4) << /*0,0,0,0*/
        camera_intrinsic_params_.ra_distortion1,    // 第一个径向畸变系数
        camera_intrinsic_params_.ra_distortion2,    // 第二个径向畸变系数
        camera_intrinsic_params_.tan_distortion1,   // 第一个切向畸变系数
        camera_intrinsic_params_.tan_distortion2    // 第二个切向畸变系数
     
    );


    if(rbg_image_data_subscribe_mode_)
    {
        video_capture_ = cv::VideoCapture(0);
        cv::Size image_size(1920, 1080); 
        cv::initUndistortRectifyMap(camera_intrinsic_matrix_mat_, camera_dist_coeffs_mat_, cv::Mat(),
                                    camera_intrinsic_matrix_mat_, image_size, CV_32FC1, undistorted_map1, undistorted_map2);
    }
    
    // 提取雷达内参
    nh_.getParam("/lidar_params/pitch", lidar_params_.pitch);
    nh_.getParam("/lidar_params/pitch_rotate", lidar_params_.pitch_rotate);
    nh_.getParam("/lidar_params/roll", lidar_params_.roll);
    nh_.getParam("/lidar_params/roll_rotate", lidar_params_.roll_rotate);
    nh_.getParam("/lidar_params/yaw", lidar_params_.yaw);
    nh_.getParam("/lidar_params/yaw_rotate", lidar_params_.yaw_rotate);
    nh_.getParam("/lidar_params/x", lidar_params_.x);
    nh_.getParam("/lidar_params/y", lidar_params_.y);
    nh_.getParam("/lidar_params/z", lidar_params_.z);

    // 提取雷达坐标系到相机坐标系的旋转平移矩阵
    std::vector<double> lidar_to_camera_rotation_matrix_vector;
    std::vector<double> lidar_to_camera_translation_matrix_vector;
    nh_.getParam("lidar_camera_params/rotation_matrix", lidar_to_camera_rotation_matrix_vector);
    nh_.getParam("lidar_camera_params/translation_matrix", lidar_to_camera_translation_matrix_vector);
    {
        Eigen::Matrix3d rotation;
        rotation << lidar_to_camera_rotation_matrix_vector[0], lidar_to_camera_rotation_matrix_vector[1], lidar_to_camera_rotation_matrix_vector[2],
                    lidar_to_camera_rotation_matrix_vector[3], lidar_to_camera_rotation_matrix_vector[4], lidar_to_camera_rotation_matrix_vector[5],
                    lidar_to_camera_rotation_matrix_vector[6], lidar_to_camera_rotation_matrix_vector[7], lidar_to_camera_rotation_matrix_vector[8];

        Eigen::Vector3d translation(lidar_to_camera_translation_matrix_vector[0], lidar_to_camera_translation_matrix_vector[1], lidar_to_camera_translation_matrix_vector[2]);
        lidar_to_camera_transformation_matrix_.linear() = rotation;
        lidar_to_camera_transformation_matrix_.translation() = translation;

        // 创建绕z轴逆时针旋转90度的旋转矩阵
        double angle_z = M_PI / 2.0; 
        Eigen::Vector3d z_axis(0, 0, 1);
        Eigen::AngleAxisd rotation_z(-angle_z, z_axis);
        Eigen::Matrix3d rotation_matrix_z = rotation_z.toRotationMatrix();

        // 在绕Z轴的旋转基础上再绕Y轴旋转
        double angle_y = lidar_params_.pitch;
        Eigen::Vector3d y_axis(0, 1, 0);
        Eigen::AngleAxisd rotation_y;
        if(lidar_params_.pitch_rotate)
        {
            rotation_y = Eigen::AngleAxisd(angle_y, y_axis);
        }
        else
        {
            rotation_y = Eigen::AngleAxisd(-angle_y, y_axis);
        }

        Eigen::Matrix3d rotation_matrix_y = rotation_y.toRotationMatrix();

        // 将两个旋转矩阵组合在一起，顺序是绕Z轴旋转然后绕Y轴旋转
        Eigen::Matrix3d combined_rotation = rotation_matrix_y * rotation_matrix_z;

        Eigen::Vector3d lidar_translation(lidar_params_.x, lidar_params_.y, lidar_params_.z);
        lidar_to_velo_transformation_matrix_ = Eigen::Affine3d::Identity();
        lidar_to_velo_transformation_matrix_.linear() = combined_rotation;
        lidar_to_velo_transformation_matrix_.translation() = lidar_translation;
    }

    // 提取ls雷达坐标系到rs雷达坐标系的旋转平移矩阵
    std::vector<double> lslidar_to_rslidar_rotation_matrix_vector;
    std::vector<double> lslidar_to_rslidar_translation_matrix_vector;
    nh_.getParam("lslidar_rslidar_params/rotation_matrix", lslidar_to_rslidar_rotation_matrix_vector);
    nh_.getParam("lslidar_rslidar_params/translation_matrix", lslidar_to_rslidar_translation_matrix_vector);
    {
        Eigen::Matrix3d rotation;
        rotation << lslidar_to_rslidar_rotation_matrix_vector[0], lslidar_to_rslidar_rotation_matrix_vector[1], lslidar_to_rslidar_rotation_matrix_vector[2],
                lslidar_to_rslidar_rotation_matrix_vector[3], lslidar_to_rslidar_rotation_matrix_vector[4], lslidar_to_rslidar_rotation_matrix_vector[5],
                lslidar_to_rslidar_rotation_matrix_vector[6], lslidar_to_rslidar_rotation_matrix_vector[7], lslidar_to_rslidar_rotation_matrix_vector[8];

        Eigen::Vector3d translation(lslidar_to_rslidar_translation_matrix_vector[0], lslidar_to_rslidar_translation_matrix_vector[1],\
                                                    lslidar_to_rslidar_translation_matrix_vector[2]);
        lslidar_to_rslidar_transformation_matrix_ = Eigen::Affine3d::Identity();
        lslidar_to_rslidar_transformation_matrix_.linear() = rotation;
        lslidar_to_rslidar_transformation_matrix_.translation() = translation;
    }

    // 提取ls雷达坐标系到rs雷达坐标系的旋转平移矩阵
    std::vector<double> lidar157_to_rslidar_rotation_matrix_vector;
    std::vector<double> lidar157_to_rslidar_translation_matrix_vector;
    nh_.getParam("lidar157_rslidar_params/rotation_matrix", lidar157_to_rslidar_rotation_matrix_vector);
    nh_.getParam("lidar157_rslidar_params/translation_matrix", lidar157_to_rslidar_translation_matrix_vector);
    {
        Eigen::Matrix3d rotation;
        rotation << lidar157_to_rslidar_rotation_matrix_vector[0], lidar157_to_rslidar_rotation_matrix_vector[1], lidar157_to_rslidar_rotation_matrix_vector[2],
                lidar157_to_rslidar_rotation_matrix_vector[3], lidar157_to_rslidar_rotation_matrix_vector[4], lidar157_to_rslidar_rotation_matrix_vector[5],
                lidar157_to_rslidar_rotation_matrix_vector[6], lidar157_to_rslidar_rotation_matrix_vector[7], lidar157_to_rslidar_rotation_matrix_vector[8];

        Eigen::Vector3d translation(lidar157_to_rslidar_translation_matrix_vector[0], lidar157_to_rslidar_translation_matrix_vector[1],\
                                                    lidar157_to_rslidar_translation_matrix_vector[2]);
        lidar157_to_rslidar_transformation_matrix_ = Eigen::Affine3d::Identity();
        lidar157_to_rslidar_transformation_matrix_.linear() = rotation;
        lidar157_to_rslidar_transformation_matrix_.translation() = translation;
    }


    // 相机到rslidar坐标系的旋转平移矩阵
    camera_to_rslidar_transformation_matrix_  = lslidar_to_rslidar_transformation_matrix_ * lidar_to_camera_transformation_matrix_.inverse();

    // 提取滤波参数
    if(lidar_camera_enable_params_.enable)
    {
        nh_.getParam("/lidar_camera_pose_calculate/filter/voxelgrid/x", lc_voxegrid_params_.x);
        nh_.getParam("/lidar_camera_pose_calculate/filter/voxelgrid/y", lc_voxegrid_params_.y);
        nh_.getParam("/lidar_camera_pose_calculate/filter/voxelgrid/z", lc_voxegrid_params_.z);
        nh_.getParam("/lidar_camera_pose_calculate/filter/passthrough_x/type", ls_passthrought_x_param_.type);
        nh_.getParam("/lidar_camera_pose_calculate/filter/passthrough_x/min", ls_passthrought_x_param_.min_d);
        nh_.getParam("/lidar_camera_pose_calculate/filter/passthrough_x/max", ls_passthrought_x_param_.max_d);
        nh_.getParam("/lidar_camera_pose_calculate/filter/passthrough_y/type", ls_passthrought_y_param_.type);
        nh_.getParam("/lidar_camera_pose_calculate/filter/passthrough_y/min", ls_passthrought_y_param_.min_d);
        nh_.getParam("/lidar_camera_pose_calculate/filter/passthrough_y/max", ls_passthrought_y_param_.max_d);
        nh_.getParam("/lidar_camera_pose_calculate/filter/passthrough_z/type", ls_passthrought_z_param_.type);
        nh_.getParam("/lidar_camera_pose_calculate/filter/passthrough_z/min", ls_passthrought_z_param_.min_d);
        nh_.getParam("/lidar_camera_pose_calculate/filter/passthrough_z/max", ls_passthrought_z_param_.max_d);
        nh_.getParam("/lidar_camera_pose_calculate/filter/ground_filter_d", lc_ground_filter_d_);
    }

    if(lidar_rect_enable_params_.enable)
    {
        nh_.getParam("/lidar_rect_calculate/filter/voxelgrid/x", lidar157_voxegrid_params_.x);
        nh_.getParam("/lidar_rect_calculate/filter/voxelgrid/y", lidar157_voxegrid_params_.y);
        nh_.getParam("/lidar_rect_calculate/filter/voxelgrid/z", lidar157_voxegrid_params_.z);
        nh_.getParam("/lidar_rect_calculate/filter/passthrough_x/type", lidar157_passthrought_x_param_.type);
        nh_.getParam("/lidar_rect_calculate/filter/passthrough_x/min", lidar157_passthrought_x_param_.min_d);
        nh_.getParam("/lidar_rect_calculate/filter/passthrough_x/max", lidar157_passthrought_x_param_.max_d);
        nh_.getParam("/lidar_rect_calculate/filter/passthrough_y/type", lidar157_passthrought_y_param_.type);
        nh_.getParam("/lidar_rect_calculate/filter/passthrough_y/min", lidar157_passthrought_y_param_.min_d);
        nh_.getParam("/lidar_rect_calculate/filter/passthrough_y/max", lidar157_passthrought_y_param_.max_d);
        nh_.getParam("/lidar_rect_calculate/filter/passthrough_z/type", lidar157_passthrought_z_param_.type);
        nh_.getParam("/lidar_rect_calculate/filter/passthrough_z/min", lidar157_passthrought_z_param_.min_d);
        nh_.getParam("/lidar_rect_calculate/filter/passthrough_z/max", lidar157_passthrought_z_param_.max_d);
        nh_.getParam("/lidar_rect_calculate/filter/euclidean_cluster/tolerance", lidar157_euclidean_cluster_param_.tolerance);
        nh_.getParam("/lidar_rect_calculate/filter/euclidean_cluster/min_size", lidar157_euclidean_cluster_param_.min_size);
        nh_.getParam("/lidar_rect_calculate/filter/euclidean_cluster/max_size", lidar157_euclidean_cluster_param_.max_size);
        nh_.getParam("/lidar_rect_calculate/filter/passthrought_z_groud_tolerance", lidar157_passthrough_z_ground_tolerance_);
        nh_.getParam("/lidar_rect_calculate/filter/ground_filter_d", lidar157_ground_filter_d_);
        nh_.getParam("/lidar_rect_calculate/filter/boundary_extraction/normal_search_radius", lidar157_boundary_extraction_param_.normal_search_radius);
        nh_.getParam("/lidar_rect_calculate/filter/boundary_extraction/search_point_num", lidar157_boundary_extraction_param_.search_point_num);
        nh_.getParam("/lidar_rect_calculate/filter/boundary_extraction/angle_tolerance", lidar157_boundary_extraction_param_.angle_tolerance);
        
        nh_.getParam("/lidar_rect_calculate/filter_segment_cloud/min_x_pose", filter_segment_cloud_param_.min_x_pose);
        nh_.getParam("/lidar_rect_calculate/filter_segment_cloud/min_y_length", filter_segment_cloud_param_.min_y_length);
        nh_.getParam("/lidar_rect_calculate/filter_segment_cloud/min_z_length", filter_segment_cloud_param_.min_z_length);
        nh_.getParam("/lidar_rect_calculate/filter_segment_cloud/cut_x_length", filter_segment_cloud_param_.cut_x_length);
        nh_.getParam("/lidar_rect_calculate/filter_segment_cloud/cut_y_length", filter_segment_cloud_param_.cut_y_length);
        nh_.getParam("/lidar_rect_calculate/filter_segment_cloud/segment_y_length", filter_segment_cloud_param_.segment_y_length);
        nh_.getParam("/lidar_rect_calculate/filter_segment_cloud/segment_z_length", filter_segment_cloud_param_.segment_z_length);
        nh_.getParam("/lidar_rect_calculate/filter_segment_cloud/segment_z_cond_length", filter_segment_cloud_param_.segment_z_cond_length);
        nh_.getParam("/lidar_rect_calculate/filter_segment_cloud/segement_y_tolerance", filter_segment_cloud_param_.segement_y_tolerance);
        nh_.getParam("/lidar_rect_calculate/filter_segment_cloud/segement_x_tolerance", filter_segment_cloud_param_.segement_x_tolerance);
    }
    
    patch_work_ = new PatchWork();
    data_subscriber_ = new DataSubscriber();
    data_subscriber_->start();

    std::string rgb_image_topic_name;
    std::string undistorted_rgb_image_topic_name;
    std::string yolo_topic_name;
    std::string deepsort_topic_name;
    std::string pose_topic_name;
    std::string target_marker_topic_name;
    std::string target_points_topic_name;
    std::string camera_state_topic_name;
    std::string bales_num_pub_topic_name;
    std::string fusion_det_task_topic_name;
    nh_.getParam("/pub_topic_name/rgb_image", rgb_image_topic_name);
    nh_.getParam("/pub_topic_name/undistorted_rgb_image", undistorted_rgb_image_topic_name);
    nh_.getParam("/pub_topic_name/yolo_image", yolo_topic_name);
    nh_.getParam("/pub_topic_name/deepsort_image", deepsort_topic_name);
    nh_.getParam("/pub_topic_name/pose_det", pose_topic_name);
    nh_.getParam("/pub_topic_name/target_points", target_points_topic_name);
    nh_.getParam("/pub_topic_name/target_marker", target_marker_topic_name);
    nh_.getParam("/sub_topic_name/algorithm_state", camera_state_topic_name);
    nh_.getParam("/pub_topic_name/bales_num_pub", bales_num_pub_topic_name);
    nh_.getParam("/pub_topic_name/fusion_det_task", fusion_det_task_topic_name);

    yolo_det_pub_ = nh_.advertise<sensor_msgs::Image>(yolo_topic_name, 1);
    pose_det_pub_ = nh_.advertise<car_interfaces::TargetDetectionInterface>(pose_topic_name, 1);
    target_marker_pub_ = nh_.advertise<visualization_msgs::Marker>(target_marker_topic_name, 1);
    target_plane_norm_vector_pub_  = nh_.advertise<visualization_msgs::Marker>("/lidar_camera_det/target_plane_norm_marker", 1);
    pcl_pub_ =  nh_.advertise<sensor_msgs::PointCloud2>(target_points_topic_name, 1);
    plane_pub_ = nh_.advertise<sensor_msgs::PointCloud2>("/lidar_camera_det/plane_cloud", 1);

    lidar157_segment_pub_ = nh_.advertise<sensor_msgs::PointCloud2>("/lidar_camera_det/segment_cloud", 1);
    lidar157_slice_pub_ = nh_.advertise<sensor_msgs::PointCloud2>("/lidar_camera_det/slice_cloud", 1);
    camera_task_service_ = nh_.advertiseService(camera_state_topic_name, &PoseDetector::HandleCameraTaskCallBack, this);

    bales_in_camera_client_ = nh_.serviceClient<car_interfaces::BalesNumInCamera>(bales_num_pub_topic_name);
    fusion_pose_task_client_ = nh_.serviceClient<car_interfaces::FusionDetTask>(fusion_det_task_topic_name);

    if(debug_mode_)
    {
        rgb_image_pub_ = nh_.advertise<sensor_msgs::Image>(rgb_image_topic_name, 1);
        undistorted_rgb_image_pub_ = nh_.advertise<sensor_msgs::Image>(undistorted_rgb_image_topic_name, 1);
        
        vox_pub_ =  nh_.advertise<sensor_msgs::PointCloud2>("/lidar_camera_det/vox_points", 1);
        pass_x_pub_ =  nh_.advertise<sensor_msgs::PointCloud2>("/lidar_camera_det/pass_x_points", 1);
        pass_y_pub_  =  nh_.advertise<sensor_msgs::PointCloud2>("/lidar_camera_det/pass_y_points", 1);
        pass_z_pub_  =  nh_.advertise<sensor_msgs::PointCloud2>("/lidar_camera_det/pass_z_points", 1);
        ground_pub_ =  nh_.advertise<sensor_msgs::PointCloud2>("/lidar_camera_det/ground_points", 1);
        
        unground_pub_ =  nh_.advertise<sensor_msgs::PointCloud2>("/lidar_camera_det/unground_points", 1);
        lslidar_to_map_pub_ = nh_.advertise<sensor_msgs::PointCloud2>("/lidar_camera_det/lslidar_map", 1);
        lslidar_to_rslidar_pub_ = nh_.advertise<sensor_msgs::PointCloud2>("/lidar_camera_det/lslidar_to_rslidar_points", 1);
        lslidar_to_front_axle_pub_ = nh_.advertise<sensor_msgs::PointCloud2>("/lidar_camera_det/lslidar_to_front_axle_points", 1);

        cast_image_pub_ = nh_.advertise<sensor_msgs::Image>("/lidar_camera_det/lidar_to_image", 1);
        lidar_to_depth_imgae_pub_ = nh_.advertise<sensor_msgs::Image>("/lidar_camera_det/depth_image", 1);
    }
    
    ROS_INFO("Init Subscriber Successfully!");

    //加载engine路径
    std::string package_path = ros::package::getPath("lidar_camera_det");
    std::string yolo_path;
    std::string deepsort_path;

    if(architecture_arm64_)
    {
       yolo_path = yolo_engine_path_arm64;
       deepsort_path = deepsort_engine_path_arm64;
    }
    else
    {
        yolo_path = yolo_engine_path;
        deepsort_path = deepsort_engine_path;
    }
    ROS_INFO("Model path print!!!");
    ROS_INFO("Model path: %s", yolo_path.c_str());
    ROS_INFO("Model path: %s", deepsort_path.c_str());

    // 创建文件流对象并打开文件
    std::string csv_file_path = package_path + "/config/" + csv_file_name;
    ROS_INFO("Csv file path: %s", csv_file_path.c_str());
    if(lidar_camera_enable_params_.enable_write_csv)
    {
        csv_file_ = std::ofstream(csv_file_path);
        // 写入标题行
        csv_file_ << "x,y,z,pitch,roll,yaw,lx,ly,distance\n";
    }
    yolo_detector_ = new YoloDetector(yolo_path, ModelType::YOLOV8, yolo_score_minimum);
    if(enable_deepsort_)
    {
        deepsort_det_pub_  = nh_.advertise<sensor_msgs::Image>(deepsort_topic_name, 1);
        yolo_detector_->InitDeepsort(deepsort_path);
    }
    running_ = true;
    try 
    {
        main_thread_ = std::thread(&PoseDetector::Run, this);
    } catch (const std::system_error& e)
    {
        std::cerr << "Main thread creation failed: " << e.what() << std::endl;
    }

    if (main_thread_.joinable()) 
    {
        ROS_INFO("\033[32mMain thread has been started!\033[0m");
    } 
    else 
    {
        ROS_INFO("\033[31mMain thread is not joinable. It may not have started!\033[0m");
    }

    try 
    {
        tf_pub_thread_ = std::thread(&PoseDetector::PubCameraLidarTf, this);
    } catch (const std::system_error& e)
    {
        std::cerr << "Tf pub thread creation failed: " << e.what() << std::endl;
    }

    if (tf_pub_thread_.joinable()) 
    {
        ROS_INFO("\033[32mTf pub thread has been started!\033[0m");
    } 
    else 
    {
        ROS_INFO("\033[31mTf pub thread is not joinable. It may not have started!\033[0m");
    }

}

void PoseDetector::Run()
{
    // 检查文件是否成功打开
    if (lidar_camera_enable_params_.enable_write_csv && !csv_file_.is_open()) 
    {
        ROS_INFO("\033[31mCsv file path not exist !!!!!\033[0m");
    }

    /******************************************************************/
    if (rbg_image_data_subscribe_mode_ && !video_capture_.isOpened())
    {
        ROS_INFO("\033[31mVideo capture open camera failed!!!!\033[0m");
    }  

    // 获取帧率和尺寸
    double fps = video_capture_.get(cv::CAP_PROP_FPS);
    int width = static_cast<int>(video_capture_.get(cv::CAP_PROP_FRAME_WIDTH));
    int height = static_cast<int>(video_capture_.get(cv::CAP_PROP_FRAME_HEIGHT));
    cv::Size size(width, height);
    /******************************************************************/

    tf2_ros::Buffer tf_buffer;
    tf2_ros::TransformListener tf_listener(tf_buffer);
    //ros::AsyncSpinner detect_thread(10);
    omp_set_num_threads(omp_threads_num_);
    //detect_thread.start();
    ros::Rate loop_rate(algorithm_hz_);
    bool enable_public_previous_frame = true; 
    while(ros::ok())
    {
        // 根据高度俯仰传感器来补偿旋转平移矩阵
        SensorData fork_head_sensor_data =  data_subscriber_->GetCarOriData();
        if(debug_mode_)
            std::cout << "Sensor data origin " << fork_head_sensor_data.pitch << " " << fork_head_sensor_data.height << std::endl;
        if(fork_head_sensor_data == SensorData())
        {
            ROS_WARN("Waiting for can feedback!!!!!!!!");
            ros::spinOnce();
            loop_rate.sleep();
            continue;
        }
        
        geometry_msgs::TransformStamped transformStamped_lidar_to_front_axle;
        geometry_msgs::TransformStamped transformStamped_lidar157_to_front_axle;
        geometry_msgs::TransformStamped transformStamped_front_axle_to_map;
        bool get_lidar_to_front_axle_tf = true;
        bool get_lidar157_to_front_axle_tf = true;
        bool get_front_axle_to_map_tf = true;
        try 
        {
            transformStamped_lidar_to_front_axle = tf_buffer.lookupTransform("front_axle", "lslidar", ros::Time(0));
        } catch (tf2::TransformException &exception) 
        {
            ROS_WARN("%s; retrying...", exception.what());
            get_lidar_to_front_axle_tf = false;
        }

        try 
        {
            transformStamped_lidar157_to_front_axle = tf_buffer.lookupTransform("front_axle", "lidar157", ros::Time(0));
        } catch (tf2::TransformException &exception) 
        {
            ROS_WARN("%s; retrying...", exception.what());
            get_lidar157_to_front_axle_tf = false;
        }

        try 
        {
            transformStamped_front_axle_to_map = tf_buffer.lookupTransform("map", "front_axle", ros::Time(0));
        } catch (tf2::TransformException &exception) 
        {
            ROS_WARN("%s; retrying...", exception.what());
            get_front_axle_to_map_tf = false;
        }
        
        Eigen::Affine3d lslidar_to_front_axle_transformation_matrix = Eigen::Affine3d::Identity();
        if(get_lidar_to_front_axle_tf)
        {
           frame_id_ = "front_axle";
        } 

        if(get_lidar157_to_front_axle_tf)
        {
           frame_id_ = "front_axle";
        } 

        if(get_lidar_to_front_axle_tf && get_front_axle_to_map_tf)
        {
            frame_id_ = "map";
        }

        Eigen::Affine3d lidar_to_sensor_data_transformation_matrix = EigenMatrixCombinedWithSensorData(\
                                            lidar_to_velo_transformation_matrix_ , fork_head_sensor_data);
        
        if((lidar_camera_enable_params_.enable && !lidar_camera_enable_params_.enable_map_coor) 
            ||  (lidar_rect_enable_params_.enable && !lidar_rect_enable_params_.enable_map_coor))
        {
            frame_id_ = "front_axle";
        }

        if(!get_lidar_to_front_axle_tf && !get_front_axle_to_map_tf)
        {
            frame_id_ = "velo_link";
            map_frame_id_eigen_matrix_.insert(std::pair<std::string, Eigen::Affine3d>(frame_id_, lidar_to_sensor_data_transformation_matrix));
        }   
        ROS_INFO("\033[32mCurrent frame link is %s!\033[0m", frame_id_.c_str());

        LocationPose location = data_subscriber_->GetCarLocation();
        if(debug_mode_)
            std::cout << "Odom car map heading " << location.heading << std::endl;
        if(frame_id_ == "map" && location.heading == std::numeric_limits<double>::min())
        {
            ROS_WARN("Waiting for odom!!!!!!!!");
            ros::spinOnce();
            loop_rate.sleep();
            continue;
        }

        // 避免相机全为0的情况
        if(!camera_intrinsic_params_.fx
        &&!camera_intrinsic_params_.fy
        &&!camera_intrinsic_params_.cx
        &&!camera_intrinsic_params_.cy)
        {
            ROS_INFO("Waitting for camera intrisic param............");
            // 处理ROS回调
            ros::spinOnce();
            loop_rate.sleep();
            continue;
        }

        std::vector<std::vector<Detection>> res_batch;
        std::vector<Detection> det_results;
        std::vector<CvDetection> det_cv_results;
        // 图像数据输入来源切换
        if(rbg_image_data_subscribe_mode_)
        {
            video_capture_.read(received_rgb_image_);
        }
        else
        {
            received_rgb_image_ = data_subscriber_->GetReceivedRGBImage();
        }

        // if(sim_mode_)
        // {
        //     algorithm_state_ = TaskType::LOCALTASK;
        // }

        // Yolov8 detection
        if(/*algorithm_state_ != TaskType::CLOSE && */enable_yolo_)
        {
            int64_t tm0 = gtm();
            if(received_rgb_image_.empty())
            {
                ROS_INFO("Waitting for rgb image data............");
                // 处理ROS回调
                ros::spinOnce();
                loop_rate.sleep();
                continue;
            }
            /**************************************************************************************/
            //相机去畸变 
            if(rbg_image_data_subscribe_mode_)
            {
                cv::Mat undistorted_rgb_image;
                std::thread correction_thread([](cv::Mat& input, cv::Mat& output, cv::Mat& map1, cv::Mat& map2) 
                {
                    cv::remap(input, output, map1, map2, cv::INTER_LINEAR);
                }, std::ref(received_rgb_image_), std::ref(undistorted_rgb_image), std::ref(undistorted_map1), std::ref(undistorted_map2));
                correction_thread.join();


                received_rgb_image_ = undistorted_rgb_image;
                // std::string save_path = "/home/jkroly/Jkroly/Code/Truck/TrayDetect/src/tray_detect/lidar_camera_det/config/image/3.png"; // 你想保存的路径
                // bool isSaved = cv::imwrite(save_path, undistorted_rgb_image);
                ROS_INFO("Rgb image undistorted finish!");

                if(debug_mode_)
                //发布校正后的图片
                {
                    cv_bridge::CvImage cv_rgb_image;
                    cv_rgb_image.encoding = sensor_msgs::image_encodings::BGR8;
                    cv_rgb_image.image = undistorted_rgb_image;
                    sensor_msgs::ImagePtr image_msg = cv_rgb_image.toImageMsg();
                    image_msg->header.stamp = ros::Time::now();
                    undistorted_rgb_image_pub_.publish(image_msg);
                }
            }
            
            if(lidar_camera_enable_params_.enable_cal)
            {
                std::string save_path = "/home/jkroly/Jkroly/Code/Truck/TrayDetect/src/lidar_camera_det/config/1.png"; 
                bool isSaved = cv::imwrite(save_path, received_rgb_image_);
            }
            
            /**************************************************************************************/

            std::vector<cv::Mat> img_batch;
            cv::Mat rgb_image_copy = received_rgb_image_.clone();
            img_batch.push_back(rgb_image_copy);
            try 
            {
                yolo_detector_->RunYoloDet(det_cv_results, img_batch, architecture_arm64_);
            }
            catch (const std::exception &ex)
            {
                ROS_WARN("%s; retrying...", ex.what());
            }

            if(det_cv_results.size() == 0)
            {
                ROS_INFO("\033[31mThe RGB image has no useful target!\033[0m");
                ros::spinOnce();
                loop_rate.sleep();
                continue;
            }

            //发布yolov5识别后的图片
            {
                cv_bridge::CvImage cv_cropped_rgb_image;
                cv_cropped_rgb_image.encoding = sensor_msgs::image_encodings::BGR8;
                cv_cropped_rgb_image.image = img_batch[0];
                sensor_msgs::ImagePtr image_msg = cv_cropped_rgb_image.toImageMsg();
                image_msg->header.stamp = ros::Time::now();
                yolo_det_pub_.publish(image_msg);
            }
       
            if(debug_mode_)
            {
                std::string class_id_str;
                std::string score_str;
                std::string detection_str;
                for(int i = 0; i < det_cv_results.size(); ++i)
                {
                    class_id_str += std::to_string(det_cv_results[i].class_id) + "; ";
                    score_str += std::to_string(det_cv_results[i].score) + "; ";
                    detection_str += std::to_string(det_cv_results[i].rect.x) + "," + std::to_string(det_cv_results[i].rect.y) + "; ";
                }

                ROS_INFO("\033[32mYolov5 detect class : %s\033[0m", class_id_str.c_str());
                ROS_INFO("\033[34mYolov5 detect conf : %s\033[0m", score_str.c_str());
                ROS_INFO("\033[32mYolov5 detect rect : %s\033[0m", detection_str.c_str());
            }
            int64_t tm1 = gtm();
	        ROS_INFO("Yolov8 cost time:%ld ms", (tm1 - tm0) / 1000);
        }
        
        // 适用扎花场测试发布任务请求 在同一帧里看到两个侧面 发布请求 
        if(/*algorithm_state_ != TaskType::CLOSE && */lidar_camera_enable_params_.enable_bales_num_call)
        {
            int bales_count; 
            int bales_front_num_count = 0;
            int bales_side_num_count = 0;
            for(int i = 0; i < det_cv_results.size(); ++i)
            {
                if(det_cv_results[i].class_id == 0)
                {
                    bales_front_num_count++;
                }
                
                if(det_cv_results[i].class_id == 1)
                {
                    bales_side_num_count++;
                }

                if(!enable_deepsort_)
                {
                    det_cv_results[i].track_id = i;
                }
            }

            // bales_count = std::max(bales_front_num_count, bales_side_num_count);
            bales_count = bales_side_num_count;
            if(enable_bales_num_call_once_ && bales_count >= 2)
            {
                car_interfaces::BalesNumInCamera srv;
                srv.request.data = std::max(bales_front_num_count, bales_side_num_count);  

                // 调用服务
                if (bales_in_camera_client_.call(srv)) 
                {
                    ROS_INFO("Success: %d, Message: %s", srv.response.success, srv.response.message.c_str());
                    enable_bales_num_call_once_ = false;
                } 
                else 
                {
                    ROS_WARN("Waiting for service camera_task_service!!!");
                }
            }
        }
    
        /*******************DeepSort****************************/
        if(/*algorithm_state_ != TaskType::CLOSE && */enable_deepsort_)
        {
            int64_t tm0 = gtm();
            cv::Mat deep_sort_rgb_mat = received_rgb_image_.clone();
            std::vector<DetectBox> deep_sort_detect_boxes;
            yolo_detector_->RunDeepsort(det_cv_results, deep_sort_rgb_mat);

            if(debug_mode_)
            {
                ROS_INFO("DeepSort box size:%d", deep_sort_detect_boxes.size());
                std::string class_id_str;
                std::string score_str;
                std::string detection_str;
                for(int i = 0; i < det_cv_results.size(); ++i)
                {
                    class_id_str += std::to_string(det_cv_results[i].class_id) + "; ";
                    score_str += std::to_string(det_cv_results[i].score) + "; ";
                    detection_str += std::to_string(det_cv_results[i].rect.x) + "," + std::to_string(det_cv_results[i].rect.y) + "; ";
                }
                ROS_INFO("\033[32mDeepsort detect class : %s\033[0m", class_id_str.c_str());
                ROS_INFO("\033[32mDeepsort detect conf : %s\033[0m", score_str.c_str());
                ROS_INFO("\033[32mDeepsort detect rect : %s\033[0m", detection_str.c_str());
            }
            //发布识别后的图片
            {
                cv_bridge::CvImage rgb_image;
                rgb_image.encoding = sensor_msgs::image_encodings::BGR8;
                rgb_image.image = deep_sort_rgb_mat;
                sensor_msgs::ImagePtr image_msg = rgb_image.toImageMsg();
                image_msg->header.stamp = ros::Time::now();
                deepsort_det_pub_.publish(image_msg);
            }
            int64_t tm1 = gtm();
	        ROS_INFO("Deepsort cost time:%ld ms", (tm1 - tm0) / 1000);
        }
        /******************************************************/

        // camera lidar pose detection
        if(/*algorithm_state_ != TaskType::CLOSE && */lidar_camera_enable_params_.enable)
        {
            int64_t tm0 = gtm();
            if(det_cv_results.size() == 0)
            {
                ROS_INFO("\033[33mYolo detection is null or not enabled!!!!\033[0m");
                ros::spinOnce();
                loop_rate.sleep();
                continue;
            }

            pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
            auto lslidar_cloud = data_subscriber_->GetReceivedLidarPoints();
            if(!lslidar_cloud.empty())
            {
                *cloud =  lslidar_cloud;
            }
            
            /************************************************************************************/
            if(debug_mode_)
            {
                ROS_INFO("\033[34mLidar points size: %d\033[0m", cloud->points.size());

                pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_to_rslidar(new pcl::PointCloud<pcl::PointXYZ>);
                pcl::transformPointCloud(*cloud, *cloud_to_rslidar, GetTransformationMatrixFromMap(map_frame_id_eigen_matrix_, "lslidar_rslidar"));
                PublishCloudRosMessage<pcl::PointXYZ>(lslidar_to_rslidar_pub_, cloud_to_rslidar, "rslidar");
  
                ROS_INFO("\033[31mLidar into rslidar link points size: %d\033[0m", cloud_to_rslidar->points.size());

                Eigen::Affine3d lslidar_to_front_axle_matrix = Eigen::Affine3d::Identity();
                bool get = ListenTFFindLatestTransformationMatrx(tf_buffer, "front_axle", "lslidar", lslidar_to_front_axle_matrix);
                if(!get)
                {
                    ROS_INFO("\033[31mListen TF target %s source %s, failing!!!!!!\033[0m", "front_axle", "lslidar");
                }
                Eigen::Affine3d front_axle_to_map_matrix  = Eigen::Affine3d::Identity();
                get = ListenTFFindLatestTransformationMatrx(tf_buffer, "map", "front_axle", front_axle_to_map_matrix);
                if(!get)
                {
                    ROS_INFO("\033[31mListen TF target %s source %s, failing!!!!!!\033[0m", "map", "front_axle");
                }
                pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_to_map(new pcl::PointCloud<pcl::PointXYZ>);
                pcl::transformPointCloud(*cloud, *cloud_to_map, front_axle_to_map_matrix * lslidar_to_front_axle_matrix);
                PublishCloudRosMessage<pcl::PointXYZ>(lslidar_to_map_pub_, cloud_to_map, "map");
            }

            int64_t tm1 = gtm();
            ROS_INFO("Pose calutate prepare data cost time:%ld ms", (tm1 - tm0) / 1000); 
            if(lidar_camera_enable_params_.enable_filter)
            {
                FilterProcess(cloud, "laser_link");
            }
            int64_t tm2 = gtm();
            ROS_INFO("Pose calutate filter cost time:%ld ms", (tm2 - tm1) / 1000);
            // 将雷达点云转换到相机坐标系下
            pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_in_camera(new pcl::PointCloud<pcl::PointXYZ>);
            pcl::transformPointCloud(*cloud, *cloud_in_camera, lidar_to_camera_transformation_matrix_);
            if(debug_mode_)
            {
                ROS_INFO("\033[32mImgae width %d height %d!\033[0m", received_rgb_image_.cols, received_rgb_image_.rows);

                pcl::PointXYZ cloud_min_point, cloud_max_point;
                pcl::getMinMax3D (*cloud_in_camera, cloud_min_point, cloud_max_point);
                ROS_INFO("\033[34mCloud in camera x range:%f %f, y range :%f %f,z range :%f %f !\033[0m", cloud_max_point.x, cloud_min_point.x, \
                        cloud_max_point.y, cloud_min_point.y, cloud_max_point.z, cloud_min_point.z);
                {
                    Eigen::Vector3d point_3d(cloud_max_point.x, cloud_max_point.y, cloud_min_point.z);
                    Eigen::Vector3d pixel_homo = camera_intrinsic_matrix_eigen_ * point_3d;
                    double z_inv = 1.0 / pixel_homo(2);
                    double u = pixel_homo(0) * z_inv;
                    double v = pixel_homo(1) * z_inv;
                    ROS_INFO("\033[32mPoint %f %f %f in pixel : %f %f!\033[0m", point_3d[0], point_3d[1], \
                            point_3d[2], u, v);
                }
                {
                    Eigen::Vector3d point_3d(cloud_min_point.x, cloud_max_point.y, cloud_min_point.z);
                    Eigen::Vector3d pixel_homo = camera_intrinsic_matrix_eigen_ * point_3d;
                    double z_inv = 1.0 / pixel_homo(2);
                    double u = pixel_homo(0) * z_inv;
                    double v = pixel_homo(1) * z_inv;
                    ROS_INFO("\033[32mPoint %f %f %f in pixel : %f %f!\033[0m", point_3d[0], point_3d[1], \
                            point_3d[2], u, v);
                }
            }
    
            /************************************************************************************/

            std::vector<FusionPoint> vector_fusion_points;
            // 初始化 u 和 v 的最大最小值
            // 解决 因为框多 但是点云有效值没有很多 可以提前筛选避免遍历次数过多 相机坐标系
            std::pair<double, double> range_u = {std::numeric_limits<double>::max(), 0};
            std::pair<double, double> range_v = {std::numeric_limits<double>::max(), 0};

            // 使用 OpenMP 进行并行处理
            #pragma omp parallel
            {
                std::vector<FusionPoint> local_fusion_points; // 每个线程的局部容器
                std::pair<double, double> local_range_u = {std::numeric_limits<double>::max(), std::numeric_limits<double>::min()};
                std::pair<double, double> local_range_v = {std::numeric_limits<double>::max(), std::numeric_limits<double>::min()};

                #pragma omp for
                for (size_t i = 0; i < cloud_in_camera->points.size(); ++i) 
                {
                    const auto& point = cloud_in_camera->points[i];
                    Eigen::Vector3d point_3d(point.x, point.y, point.z);
                    Eigen::Vector3d pixel_homo = camera_intrinsic_matrix_eigen_ * point_3d;
                    double z_inv = 1.0 / pixel_homo(2);
                    double u = pixel_homo(0) * z_inv;
                    double v = pixel_homo(1) * z_inv;

                    if (u >= 0 && u < received_rgb_image_.cols && v >= 0 && v < received_rgb_image_.rows) 
                    {
                        // 更新局部范围
                        local_range_u.first = std::min(local_range_u.first, u);
                        local_range_u.second = std::max(local_range_u.second, u);
                        local_range_v.first = std::min(local_range_v.first, v);
                        local_range_v.second = std::max(local_range_v.second, v);
                        
                        local_fusion_points.emplace_back(point.x, point.y, u, v, point.z);
                    }
                }

                // 在主线程中合并结果
                #pragma omp critical
                {
                    vector_fusion_points.insert(vector_fusion_points.end(), local_fusion_points.begin(), local_fusion_points.end());
                    range_u.first = std::min(range_u.first, local_range_u.first);
                    range_u.second = std::max(range_u.second, local_range_u.second);
                    range_v.first = std::min(range_v.first, local_range_v.first);
                    range_v.second = std::max(range_v.second, local_range_v.second);
                }
            }
            if(debug_mode_)
            {
                ROS_INFO("\033[34mRange u %f %f , range v :%f %f !\033[0m", range_u.first, range_u.second, range_v.first, range_v.second);
            }
            int64_t tm3 = gtm();
	        ROS_INFO("Pose calutate part vector_fusion_points cost time:%ld ms", (tm3 - tm2) / 1000);
            /************************************************************************************/
            // 发布 雷达映射到相机的rgb图像
            if(debug_mode_)
            {
                cv::Mat rgb_copy_image = received_rgb_image_.clone();
                for(int i = 0; i < vector_fusion_points.size(); ++i)
                {
                    cv::circle(rgb_copy_image, cv::Point(vector_fusion_points[i].u, vector_fusion_points[i].v), 2, cv::Scalar(0, 255, 0), -1);
                }
                cv_bridge::CvImage cv_cast_rgb_image;
                cv_cast_rgb_image.encoding = sensor_msgs::image_encodings::BGR8;
                cv_cast_rgb_image.image = rgb_copy_image;
                sensor_msgs::ImagePtr image_msg = cv_cast_rgb_image.toImageMsg();
                image_msg->header.stamp = ros::Time::now();
                cast_image_pub_.publish(image_msg);
            }

            // 计算位姿
            pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_targets(new pcl::PointCloud<pcl::PointXYZ>);
            Eigen::Affine3d lidar_to_camera_transformation_matrix_inverse = lidar_to_camera_transformation_matrix_.inverse();
            int count = 0;
            std::vector<TargetNode> vector_targetnodes;
            for(int i = 0; i < det_cv_results.size(); ++i)
            {
                CvDetection result_detection_node = det_cv_results[i];
                // 获取检测框的 u 和 v 范围
                double u_min_det = result_detection_node.rect.x;
                double u_max_det = result_detection_node.rect.x + result_detection_node.rect.width;
                double v_min_det = result_detection_node.rect.y;
                double v_max_det = result_detection_node.rect.y + result_detection_node.rect.height;

                // 判断检测框是否在 range_u 和 range_v 的区间内
                bool is_within_range_u = (u_min_det >= range_u.first && u_max_det <= range_u.second);
                bool is_within_range_v = (v_min_det >= range_v.first && v_max_det <= range_v.second);

                if (!is_within_range_u || !is_within_range_v) 
                {
                    if(debug_mode_)
                    {
                        ++count;
                        ROS_INFO("\033[34mdet_cv_results pass count: %d\033[0m", count);
                    }
                   continue;
                } 
               
                std::pair<double,double> range_x,range_y;
                range_x.first = result_detection_node.rect.x;
                range_x.second = result_detection_node.rect.x + result_detection_node.rect.width;
                range_y.first = result_detection_node.rect.y;
                range_y.second = result_detection_node.rect.y + result_detection_node.rect.height;
                TargetNode target;
                target.yolo_result = result_detection_node;
                pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_target(new pcl::PointCloud<pcl::PointXYZ>);
     
                for (const auto& point : vector_fusion_points) 
                {
                    if((point.u >= range_x.first && point.u <= range_x.second)
                        &&(point.v >= range_y.first && point.v <= range_y.second))
                    {
                        pcl::PointXYZ pcl_point(point.x, point.y, point.z);
                        cloud_target->points.emplace_back(pcl_point);
                    }
                }

                if(cloud_target->points.size() == 0)
                {
                    continue;
                }

                pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_target_in_front_axle(new pcl::PointCloud<pcl::PointXYZ>);
  
                Eigen::Affine3d lslidar_to_front_axle_matrix = Eigen::Affine3d::Identity();
                bool get = ListenTFFindLatestTransformationMatrx(tf_buffer, "front_axle", "lslidar", lslidar_to_front_axle_matrix);
                if(!get)
                {
                    ROS_INFO("\033[31mListen TF target %s source %s, failing!!!!!!\033[0m", "front_axle", "lslidar");
                }

                pcl::transformPointCloud(*cloud_target, *cloud_target_in_front_axle, \
                                        lslidar_to_front_axle_matrix * \
                                        lidar_to_camera_transformation_matrix_inverse);
                Eigen::Vector4f centroid;
                pcl::compute3DCentroid(*cloud_target_in_front_axle, centroid);
                pcl::PointXYZ cloud_min_point, cloud_max_point;
                pcl::getMinMax3D (*cloud_target_in_front_axle, cloud_min_point, cloud_max_point);
                Eigen::Vector3d stable_director_vector;
                location = data_subscriber_->GetCarLocation();
                stable_director_vector = ComputerDirectionVector(cloud_target_in_front_axle, lc_ground_filter_d_, location, \
                                                                false);
                if(stable_director_vector == Eigen::Vector3d())
                {
                    continue;
                }

                tf2::Quaternion q = ComputeQuaternionFromNormal(stable_director_vector);
                tf2::Matrix3x3 m(q);
                double roll, pitch, yaw;
                m.getRPY(roll, pitch, yaw);
                if(debug_mode_)
                    ROS_INFO("\033[31mTarget front axle pitch %f; roll : %f, yaw : %f !\033[0m", \
                        pitch, roll, yaw);
                target.width = cloud_max_point.y - cloud_min_point.y;
                target.height = cloud_max_point.z - cloud_min_point.z;
                if(result_detection_node.class_id == 0)
                {
                    target.length = target_size_params_.length;
                }
                if(result_detection_node.class_id == 1)
                {
                    target.length = target_size_params_.width;
                }
                double x_offset = target_offset_distance_in_front_axle_ * std::cos(yaw);
                double y_offset = target_offset_distance_in_front_axle_ * std::sin(yaw);
                Eigen::Vector4f centroid_in_map;
                if(lidar_camera_enable_params_.enable_map_coor && frame_id_ == "map")
                {
                    Eigen::Affine3d front_axle_to_map_matrix  = Eigen::Affine3d::Identity();
                    bool get = ListenTFFindLatestTransformationMatrx(tf_buffer, "map", "front_axle", front_axle_to_map_matrix);
                    if(!get)
                    {
                        ROS_INFO("\033[31mListen TF target %s source %s, failing!!!!!!\033[0m", "map", "front_axle");
                    }
                    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_target_in_map(new pcl::PointCloud<pcl::PointXYZ>);
                    pcl::transformPointCloud(*cloud_target_in_front_axle, *cloud_target_in_map, \
                                         front_axle_to_map_matrix);
                    pcl::compute3DCentroid(*cloud_target_in_map, centroid_in_map);
                    location = data_subscriber_->GetCarLocation();
                    stable_director_vector = ComputerDirectionVector(cloud_target_in_map, lc_ground_filter_d_, location, \
                                                                    true);
                    if(stable_director_vector == Eigen::Vector3d())
                    {
                        continue;
                    }
                    tf2::Quaternion q = ComputeQuaternionFromNormal(stable_director_vector);
                    tf2::Matrix3x3 m(q);
                    m.getRPY(roll, pitch, yaw);

                    if(debug_mode_)
                    {
                        ROS_INFO("\033[31mTarget map director %f  %f %f !\033[0m", \
                                stable_director_vector[0], stable_director_vector[1], stable_director_vector[2]);
                        ROS_INFO("\033[31mTarget map pitch %f; roll : %f, yaw : %f !\033[0m", \
                                pitch, roll, yaw);
                                
                    }
                
                    Eigen::Vector3d centroid_in_front_axle_fix_offset = Eigen::Vector3d(centroid[0] - x_offset, \
                                                                centroid[1] - y_offset + target_offset_y_in_front_axle_, centroid[2]);
                    Eigen::Vector3d centroid_in_map_fix_offset = front_axle_to_map_matrix * centroid_in_front_axle_fix_offset;
                    target.pose = cv::Point3d(centroid_in_map_fix_offset[0], \
                                                centroid_in_map_fix_offset[1], centroid_in_map_fix_offset[2]);
                    target.local_pose = cv::Point3d(centroid_in_map_fix_offset[0] - location.x, \
                                                centroid_in_map_fix_offset[1] - location.y, centroid_in_map_fix_offset[2]);
                    *cloud_targets += *cloud_target_in_map;
                    target.cloud = cloud_target_in_map;
                }
                else
                {
                    *cloud_targets += *cloud_target_in_front_axle;
                    target.cloud = cloud_target_in_front_axle;
                    target.pose = cv::Point3d(centroid[0] - x_offset, \
                                                centroid[1] - y_offset + target_offset_y_in_front_axle_, centroid[2]);
                    target.local_pose = target.pose;
                }

                if(lidar_camera_enable_params_.enable_radian)
                {
                    target.angle = cv::Point3d(pitch, roll, yaw);
                }
                else
                {
                    target.angle = cv::Point3d(pitch * 180.0 / M_PI, roll * 180.0 / M_PI, yaw * 180.0 / M_PI);
                }
                
                location = data_subscriber_->GetCarLocation();
                // 雷达俯仰角矫正 最小检测距离检测
                double distance;
                if(lidar_camera_enable_params_.enable_map_coor && frame_id_ == "map")
                    distance = std::sqrt(std::pow(centroid_in_map[0] - location.x, 2) + std::pow(centroid_in_map[1] - location.y, 2));
                else
                    distance = std::sqrt(std::pow(centroid[0], 2) + std::pow(centroid[1], 2));
                target.distance = distance;
                if(distance <= min_detect_distance_)
                {
                    enable_public_previous_frame = true;
                }
                else
                {
                    enable_public_previous_frame = false;
                }
            
                if(debug_mode_)
                {
                    ROS_INFO("\033[34mTarget cloud size %d\033[0m", cloud_target_in_front_axle->size());

                    ROS_INFO("\033[34mSensor data pitch and height: %f, %f\033[0m", fork_head_sensor_data.pitch * 180.0 / M_PI, fork_head_sensor_data.height);

                    ROS_INFO("\033[34mDetect cloud rect result: %d, %d\033[0m", result_detection_node.rect.x, result_detection_node.rect.y);

                    ROS_INFO("\033[34mDetect cloud centriod result pose: %f  %f  %f\033[0m", centroid[0], centroid[1], centroid[2]);
                }
                
                // ROS_INFO("\033[31mID : %d !\033[0m", target.yolo_result.class_id);
                // ROS_INFO("\033[31mCar map pitch %f; target pitch : %f !\033[0m", location.pitch, pitch);
                // ROS_INFO("\033[31mCar map roll %f; target roll : %f !\033[0m", location.roll, roll);
                // ROS_INFO("\033[31mCar map heading %f; target yaw : %f !\033[0m", location.heading, yaw);
                if(lidar_camera_enable_params_.enable_write_csv)
                // if(lidar_camera_enable_params_.enable_write_csv && result_detection_node.rect.x >= 839 && result_detection_node.rect.x <= 842
                //     && result_detection_node.rect.y >490 && result_detection_node.rect.y <= 500)
                {
                    // csv_file_ << "x,y,z,pitch,roll,yaw,lx,ly,distance\n"
                    csv_file_ << target.pose.x << "," << target.pose.y <<  ","  << target.pose.z << ","\
                            << pitch * 180.0 / M_PI << "," << roll * 180.0 / M_PI  << "," << yaw * 180.0 / M_PI << ","\
                            << target.local_pose.x << "," << target.local_pose.y << "," << target.distance <<  "\n";
                }

                vector_targetnodes.emplace_back(target);
                usleep(calculate_pose_time_sleep_);
            }
            int64_t tm4 = gtm();
	        ROS_INFO("Pose calutate det_cv_results cost time:%ld ms", (tm4 - tm3) / 1000); 
            

            // 遍历并修改  工程场景中不需要额外计算
            // for(int i = 0; i < vector_targetnodes.size(); ++i)
            // {
            //     TargetNode target_side = vector_targetnodes[i];
            //     if(!target_side.is_bind && target_side.yolo_result.class_id == 1)
            //     {
            //         for(int j = 0; j < vector_targetnodes.size(); ++j)
            //         {
            //             TargetNode target = vector_targetnodes[j];
            //             if(target.is_bind || target.yolo_result.class_id == 1)
            //                 continue;
            //             cv::Point3d diff_pose = target_side.pose - target.pose;
            //             double distance = std::sqrt(std::pow(diff_pose.x, 2) + std::pow(diff_pose.y, 2));
            //             double diff_roll = std::abs(target_side.angle.y - target.angle.y);
            //             double diff_pitch = std::abs(target_side.angle.x - target.angle.x);
            //             ROS_INFO("\033[31mTarget side pitch %f; roll : %f, yaw : %f !\033[0m", \
            //                     target_side.angle.x, target_side.angle.y, target_side.angle.z);
            //             ROS_INFO("\033[31mTarget pitch %f; roll : %f, yaw : %f !\033[0m", \
            //                     target.angle.x, target.angle.y, target.angle.z);
            //             ROS_INFO("\033[32m Max distance : %f, distance : %f, diff_roll %f, diff_pitch %f!\033[0m",\
            //                     max_bind_distance_, distance, diff_roll, diff_pitch);
            //             if(distance < max_bind_distance_ && diff_roll < bind_tolerance_params_.roll && diff_pitch < bind_tolerance_params_.pitch)
            //             {
            //                 vector_targetnodes[i].is_bind = true;
            //                 vector_targetnodes[j].is_bind = true;
            //                 std::cout << "binding " << std::endl;
            //             }
            //         }
            //     }
            // }
            // int64_t tm5 = gtm();
	        // ROS_INFO("Pose calutate bind front side cost time:%ld ms", (tm5 - tm4) / 1000);
            car_interfaces::TargetDetectionInterface msg;
            car_interfaces::Object minimum_distance_msg_object;
            minimum_distance_msg_object.distance = std::numeric_limits<double>::max();
            for(int i = 0; i < vector_targetnodes.size(); ++i)
            {
                TargetNode target = vector_targetnodes[i];
                // if(target.is_bind && target.yolo_result.class_id == 1)
                // {
                //     continue;
                // }
                car_interfaces::Object msg_object;
                msg_object.conf = target.yolo_result.score;
                msg_object.class_id = target.yolo_result.class_id;
                msg_object.track_id = target.yolo_result.track_id;
                msg_object.x = target.pose.x;
                msg_object.y = target.pose.y;
                msg_object.z = target.pose.z;
                msg_object.l_x = target.local_pose.x;
                msg_object.l_y = target.local_pose.y;
                msg_object.l_z = target.local_pose.z;
    
                msg_object.yaw = target.angle.z;
                msg_object.pitch = target.angle.x;
                msg_object.roll = target.angle.y;

                msg_object.degree = msg_object.yaw * 180.0 / M_PI;
                msg_object.distance = target.distance;
                msg_object.height = target.pose.z;
                msg_object.target_width = target.width;
                msg_object.target_height = target.height;
                msg.objects.push_back(msg_object);
                if(/*msg_object.class_id == 0 &&*/ minimum_distance_msg_object.distance > msg_object.distance)
                {
                    minimum_distance_msg_object = msg_object;
                }
                tf2::Quaternion q;
                q.setRPY(target.angle.y, target.angle.x, target.angle.z);

                // 发布平面拟合法向量
                PublishMarker(target_plane_norm_vector_pub_, target, q, cv::Point3d(0.2, 0.04, 0.04), \
                                        cv::Point3d(1, 0, 0), visualization_msgs::Marker::ARROW, \
                                        "normal_vector");
                PublishMarker(target_marker_pub_, target, q, cv::Point3d(0, 0, 0), \
                                        cv::Point3d(0, 0, 1), visualization_msgs::Marker::CUBE, \
                                        "cotton");
                PublishMarker(target_marker_pub_, target, q, cv::Point3d(2, 0.05, 0.05), \
                                        cv::Point3d(0, 1, 0), visualization_msgs::Marker::ARROW, \
                                        "cotton_vector");
                if(debug_mode_)
                {
                    std::stringstream str;
                    str << "\033[34m" << "Detect result: " << "angle: " << target.angle.x << " " << target.angle.y << " "  \
                    << target.angle.z << " pose: " << target.pose.x <<  " " << target.pose.y << " " << target.pose.z <<  \
                    " width: " << target.width << " height: " << target.height << " !";
                    ROS_INFO_STREAM(str.str());
                }
            }
            PublishCloudRosMessage<pcl::PointXYZ>(pcl_pub_, cloud_targets, frame_id_);

            if(enable_public_previous_frame 
                && msg_previous_frame_ != car_interfaces::TargetDetectionInterface())
            {
                ROS_INFO("\033[32mPublish previous frame!\033[0m");
                pose_det_pub_.publish(msg_previous_frame_);
            }
            else
            {   
                std_msgs::Header header;
                header.stamp = ros::Time::now();  
                header.frame_id = frame_id_;  
                msg.header = header;
                pose_det_pub_.publish(msg);
                msg_previous_frame_ = msg;
            }
            
            if(enable_fusion_det_task_call_once_ \
                && minimum_distance_msg_object.target_height != 0 \
                && minimum_distance_msg_object.target_width != 0) 
            {
                car_interfaces::FusionDetTask srv;
                srv.request.x = minimum_distance_msg_object.x;
                srv.request.y = minimum_distance_msg_object.y;
                srv.request.z = minimum_distance_msg_object.z;
                srv.request.width = minimum_distance_msg_object.target_width;
                srv.request.height = minimum_distance_msg_object.target_height;
                srv.request.yaw = minimum_distance_msg_object.yaw;  

                // 调用服务
                if (fusion_pose_task_client_.call(srv)) 
                {
                    ROS_INFO("Success: %d, Message: %s", srv.response.success, srv.response.message.c_str());
                    enable_fusion_det_task_call_once_ = false;
                } 
                else 
                {
                    ROS_WARN("Waiting for service camera_task_service!!!");
                }
            }
            
            std::vector<std::vector<car_interfaces::Object>> groups_filter_by_dis;  
            if(msg.objects.size() >= 4)
            {
                for (const auto& obj : msg.objects) 
                {
                    float dist = ObjectDistanceToOrigin(obj); 
                    bool assigned = false;

                    // 遍历每个组，检查物体是否属于某个已有组
                    for (auto& group : groups_filter_by_dis) 
                    {
                        if (std::fabs(ObjectDistanceToOrigin(group[0]) - dist) < stack_tolerance_params_.distance \
                            && std::fabs(group[0].x - obj.x) < stack_tolerance_params_.x \
                            && std::fabs(group[0].y - obj.y) < stack_tolerance_params_.y) 
                        {
                            //ROS_INFO("\033[31m Four bales segment task ditance %f; group 0 distance : %f !!\033[0m", \
                                 dist, ObjectDistanceToOrigin(group[0]));
                            group.push_back(obj);  
                            assigned = true;
                            break;
                        }
                    }

                    // 如果物体没有被分配到任何组，则创建新组
                    if (!assigned) 
                    {
                        groups_filter_by_dis.push_back({obj});
                    }
                }

                // 对每一组内的物体按到原点的距离排序
                for (auto it = groups_filter_by_dis.begin(); it != groups_filter_by_dis.end(); ) 
                {
                    if (it->size() < 4) 
                    {
                        it = groups_filter_by_dis.erase(it);
                    } 
                    else 
                    {
                        std::sort(it->begin(), it->end(), [](const car_interfaces::Object& a, const car_interfaces::Object& b) 
                        {
                            return ObjectDistanceToOrigin(a) < ObjectDistanceToOrigin(b);
                        });
                        ++it; 
                    }
                }

                // 对所有的组根据组内的最小距离进行排序
                std::sort(groups_filter_by_dis.begin(), groups_filter_by_dis.end(), [] \
                    (const std::vector<car_interfaces::Object>& a, const std::vector<car_interfaces::Object>& b) \
                    {return ObjectDistanceToOrigin(a[0]) < ObjectDistanceToOrigin(b[0]);});
            }
            //enable_four_bales_catch_task_call_once_ = true;
            // ROS_INFO("\033[31m Four bales detect result %d; first size : %d !!\033[0m", \
            //                      groups_filter_by_dis.size(), groups_filter_by_dis[0].size());

            if(enable_four_bales_catch_task_call_once_ \
                && !groups_filter_by_dis.empty() \
                && !groups_filter_by_dis[0].empty() \
                && groups_filter_by_dis[0].size() >= 4)
            {
                car_interfaces::Object mediean_object;
                for(auto& obj : groups_filter_by_dis[0])
                {
                    mediean_object.x += obj.x;
                    mediean_object.y += obj.y;
                    mediean_object.z += obj.z;
                    mediean_object.yaw += obj.yaw;
            
                }
                int group_size = groups_filter_by_dis[0].size();
                mediean_object.x /= group_size;
                mediean_object.y /= group_size;
                mediean_object.z /= group_size;
                mediean_object.yaw /= group_size;
                mediean_object.target_width = groups_filter_by_dis[0][0].target_width * 2;
                mediean_object.target_height = groups_filter_by_dis[0][0].target_height * 2;

                Eigen::Affine3d map_to_front_axle_matrix  = Eigen::Affine3d::Identity();
                bool get = ListenTFFindLatestTransformationMatrx(tf_buffer, "front_axle", "map", map_to_front_axle_matrix);
                if(!get)
                {
                    ROS_INFO("\033[31mListen TF target %s source %s, failing!!!!!!\033[0m", "map", "front_axle");
                }
                Eigen::Vector3d pose_in_map = Eigen::Vector3d(mediean_object.x, mediean_object.y, mediean_object.z);
                Eigen::Vector3d pose_in_front_axle = map_to_front_axle_matrix * pose_in_map;
                pose_in_front_axle[1] +=  stack_tolerance_params_.y_offset;

                pose_in_map = map_to_front_axle_matrix.inverse() * pose_in_front_axle;
                car_interfaces::FusionDetTask srv;
                srv.request.x = pose_in_map[0];
                srv.request.y = pose_in_map[1];
                srv.request.z = pose_in_map[2];
                srv.request.width = mediean_object.target_width;
                srv.request.height = mediean_object.target_height;
                srv.request.yaw = mediean_object.yaw;  
                ROS_INFO("Four bales catch task call once : x :%f, y:%f, z:%f, width:%f, height:%f, yaw:%f", \
                        srv.request.x, srv.request.y, srv.request.z, srv.request.width, srv.request.height, srv.request.yaw);
                // 调用服务
                if (fusion_pose_task_client_.call(srv)) 
                {
                    ROS_INFO("Success: %d, Message: %s", srv.response.success, srv.response.message.c_str());
                    enable_four_bales_catch_task_call_once_ = false;
                } 
                else 
                {
                    ROS_WARN("Waiting for service camera_task_service!!!");
                }
            }
	        int64_t tm6 = gtm();
            ROS_INFO("Pose calutate publish msg marker srv cost time:%ld ms", (tm6 - tm4) / 1000);
	        ROS_INFO("Pose calutate cost time:%ld ms", (tm6 - tm0) / 1000); 
            ROS_INFO("\033[34mCreate detection msg successfully!\033[0m");
        }

        // lidar157 cluster
        if(/*algorithm_state_ != TaskType::CLOSE && */lidar_rect_enable_params_.enable)
        {
            int64_t tm0 = gtm();
            pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
            
            if(!data_subscriber_->GetReceivedLidar157Points().empty())
            {
                pcl::copyPointCloud(data_subscriber_->GetReceivedLidar157Points(), *cloud);
            }
            
            if(cloud->empty())
            {
                ROS_INFO("\033[31mLidar points is empty!!!!!!\033[0m");
                ros::spinOnce();
                loop_rate.sleep();
                continue;
            }
    
            pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_target_in_rslidar(new pcl::PointCloud<pcl::PointXYZ>);
            pcl::transformPointCloud(*cloud, *cloud_target_in_rslidar, lidar157_to_rslidar_transformation_matrix_);
            ROS_INFO("\033[31mLidar points size : %d !\033[0m", cloud_target_in_rslidar->points.size());
            /************************************************************************************/
            
            if(lidar_rect_enable_params_.enable_filter)
            {
                int64_t tm0 = gtm();
                std::string frame_id = "rslidar";
                pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_temp(new pcl::PointCloud<pcl::PointXYZ>);
                pcl::copyPointCloud(*cloud_target_in_rslidar, *cloud_temp);

                VoxelGridFilter(cloud_temp, cloud_target_in_rslidar, lidar157_voxegrid_params_);
                pcl::copyPointCloud(*cloud_target_in_rslidar, *cloud_temp);
                if(debug_mode_)
                {
                    PublishCloudRosMessage<pcl::PointXYZ>(vox_pub_, cloud_target_in_rslidar, frame_id);
                    ROS_INFO("\033[34mVoxelGridFilter cloud size: %d\033[0m", cloud_target_in_rslidar->points.size());
                }

                PassThroughFilter(cloud_temp, cloud_target_in_rslidar, lidar157_passthrought_x_param_);
                pcl::copyPointCloud(*cloud_target_in_rslidar, *cloud_temp);
                if(debug_mode_)
                {
                    PublishCloudRosMessage<pcl::PointXYZ>(pass_x_pub_, cloud_target_in_rslidar, frame_id);
                    ROS_INFO("\033[34mPassThroughFilter X cloud size: %d\033[0m", cloud_target_in_rslidar->points.size());
                }

                PassThroughFilter(cloud_temp, cloud_target_in_rslidar, lidar157_passthrought_y_param_);
                pcl::copyPointCloud(*cloud_target_in_rslidar, *cloud_temp);
                if(debug_mode_)
                {
                    // 计算宽度高度
                    pcl::PointXYZ cloud_min_point, cloud_max_point;
                    pcl::getMinMax3D (*cloud_target_in_rslidar, cloud_min_point, cloud_max_point);
                    ROS_INFO("\033[34mDistance %fm x range:%f %f, z range :%f %f !\033[0m", lidar157_passthrought_y_param_.max_d, cloud_max_point.x, cloud_min_point.x, cloud_max_point.z, cloud_min_point.z);
                    PublishCloudRosMessage<pcl::PointXYZ>(pass_y_pub_, cloud_target_in_rslidar, frame_id);
                    ROS_INFO("\033[34mPassThroughFilter Y cloud size: %d\033[0m", cloud_target_in_rslidar->points.size());
                }
               

                PassThroughFilter(cloud_temp, cloud_target_in_rslidar, lidar157_passthrought_z_param_);
                pcl::copyPointCloud(*cloud_target_in_rslidar, *cloud_temp);
                if(debug_mode_)
                {
                    PublishCloudRosMessage<pcl::PointXYZ>(pass_z_pub_, cloud_target_in_rslidar, frame_id);
                    ROS_INFO("\033[34mPassThroughFilter Z cloud size: %d\033[0m", cloud_target_in_rslidar->points.size());
                }

                // pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_ground(new pcl::PointCloud<pcl::PointXYZ>);
                // patch_work_->estimate_ground(cloud_temp, cloud_ground, cloud_target_in_rslidar);
                
                // if(debug_mode_)
                // {
                //     PublishCloudRosMessage<pcl::PointXYZ>(ground_pub_, cloud_ground, frame_id);
                //     PublishCloudRosMessage<pcl::PointXYZ>(unground_pub_, cloud_target_in_rslidar, frame_id);
                //     if(lidar_rect_enable_params_.enable_cal)
                //     {
                //         if(pcl::io::savePCDFileASCII("/home/jkroly/Jkroly/Code/Truck/TrayDetect/src/lidar_camera_det/config/1.pcd", *cloud_target_in_rslidar) == -1) 
                //         {
                //             PCL_ERROR("Error saving PCD file!\n");
                //             return;
                //         }
                //     }

                //     ROS_INFO("\033[34mPatch work Segementation cloud size: %d\033[0m", cloud_target_in_rslidar->points.size());
                // }
                int64_t tm1 = gtm();
                ROS_INFO("Pose calutate filter cost time:%ld ms", (tm1 - tm0) / 1000);
            }
            
            Eigen::Affine3d lidar157_to_front_axle_matrix = Eigen::Affine3d::Identity();
            bool get = ListenTFFindLatestTransformationMatrx(tf_buffer, "front_axle", "lidar157", lidar157_to_front_axle_matrix);
            if(!get)
            {
                ROS_INFO("\033[31mListen TF target %s source %s, failing!!!!!!\033[0m", "front_axle", "lidar157");
            }
            pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_target_in_front_axle(new pcl::PointCloud<pcl::PointXYZ>);
            pcl::transformPointCloud(*cloud_target_in_rslidar, *cloud_target_in_front_axle, \
                                        lidar157_to_front_axle_matrix * \
                                        lidar157_to_rslidar_transformation_matrix_.inverse());
            if(debug_mode_)
                PublishCloudRosMessage<pcl::PointXYZ>(lslidar_to_front_axle_pub_, cloud_target_in_front_axle, frame_id_);
            std::vector<pcl::PointCloud<pcl::PointXYZ>::Ptr> segment_clouds;
            if(cloud_target_in_front_axle->points.size() > 20000)
            {
                continue;
            }
            EuclideanClusterExtraction(cloud_target_in_front_axle, segment_clouds, lidar157_euclidean_cluster_param_);
            std::vector<TargetNode> target_nodes; 
            pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_targets(new pcl::PointCloud<pcl::PointXYZ>);
            pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_planes(new pcl::PointCloud<pcl::PointXYZ>);
            pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_boundarys(new pcl::PointCloud<pcl::PointXYZ>);
            car_interfaces::TargetDetectionInterface msg;
            ROS_INFO("\033[32mOrigin Segment_clouds size %d!!!\033[0m", segment_clouds.size());
            int segmen_size = segment_clouds.size();
            for(int i = 0; i < segmen_size; ++i)
            {
                ROS_INFO("\033[32mCurrent segment index is %d !\033[0m", i);
                Eigen::Vector4f centroid;
                pcl::compute3DCentroid(*segment_clouds[i], centroid);
                pcl::PointXYZ cloud_min_point, cloud_max_point;
                pcl::getMinMax3D(*segment_clouds[i], cloud_min_point, cloud_max_point);
                double x_length = cloud_max_point.x - cloud_min_point.x;
                double y_length = cloud_max_point.y - cloud_min_point.y;
                double z_length = cloud_max_point.z - cloud_min_point.z;
                double min_z_value = cloud_min_point.z;

                if(centroid[0] < filter_segment_cloud_param_.min_x_pose 
                    || y_length < filter_segment_cloud_param_.min_y_length
                    || z_length < filter_segment_cloud_param_.min_z_length)
                {
                    ROS_INFO("\033[33mCurrent segment index is %d  failed for centroid[0] %f, y_length %f, z_length %f !\033[0m", \
                            i, centroid[0], y_length, z_length);
                    continue;
                }
                

                if(lidar157_det_type_ == 2)
                {
                    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_pass_y(new pcl::PointCloud<pcl::PointXYZ>);
                    PassThroughParameters passthrough_y_param("y", -4, 0);
                    PassThroughFilter(segment_clouds[i], cloud_pass_y, passthrough_y_param);
                    pcl::copyPointCloud(*cloud_pass_y, *segment_clouds[i]);
                }

                *cloud_targets += *segment_clouds[i];
                pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_cut(new pcl::PointCloud<pcl::PointXYZ>);
                // 棉包在雷达前侧
                if(lidar157_det_type_ == 1)
                {
                    PassThroughFilter(segment_clouds[i], \
                                cloud_cut, \
                                PassThroughParameters("x", cloud_min_point.x, \
                                                    cloud_min_point.x + filter_segment_cloud_param_.cut_x_length));
                }

                // 棉包在雷达右侧
                if(lidar157_det_type_ == 2)
                {
                    PassThroughFilter(segment_clouds[i], \
                                    cloud_cut, \
                                    PassThroughParameters("y", cloud_max_point.y - filter_segment_cloud_param_.cut_y_length, \
                                                        cloud_max_point.y));
                }
                

                if(cloud_cut->points.size() == 0)
                {
                    ROS_INFO("\033[33mCurrent segment index is %d  failed for cut !\033[0m", i);
                    continue;
                }
                TargetNode target;
                pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_plane(new pcl::PointCloud<pcl::PointXYZ>);
                RansacPlaneSegementation(cloud_cut, cloud_plane, lidar157_ground_filter_d_);
                if(cloud_plane->points.size() == 0)
                {
                    ROS_INFO("\033[33mCurrent segment index is %d  failed for plane !\033[0m", i);
                    continue;
                }
                ROS_INFO("\033[34mRansacPlaneSegementation cloud size: %d\033[0m", cloud_plane->points.size());

                Eigen::Vector3d stable_director_vector;
                // 车辆x轴 大于 棉包 x轴  拟合平面朝向x轴负方向
                if(lidar_rect_enable_params_.enable_map_coor)
                {   
                    Eigen::Affine3d front_axle_to_map_matrix = Eigen::Affine3d::Identity();
                    bool get = ListenTFFindLatestTransformationMatrx(tf_buffer, "map", "front_axle", front_axle_to_map_matrix);
                    if(!get)
                    {
                        ROS_INFO("\033[31mListen TF target %s source %s, failing!!!!!!\033[0m", "map", "front_axle");
                    }
                    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_plane_map(new pcl::PointCloud<pcl::PointXYZ>);
                    pcl::transformPointCloud(*cloud_plane, *cloud_plane_map, \
                                        front_axle_to_map_matrix);
                    target.cloud = cloud_plane_map;
                    pcl::compute3DCentroid(*cloud_plane_map, centroid);
                    target.pose = cv::Point3d(centroid[0], centroid[1], centroid[2]);
                }
                else
                {
                    target.cloud = cloud_plane;
                    pcl::compute3DCentroid(*cloud_plane, centroid);
                    target.pose = cv::Point3d(centroid[0], centroid[1], centroid[2]);
                }
                
                location = data_subscriber_->GetCarLocation();
                stable_director_vector = ComputerDirectionVector(target.cloud, lidar157_ground_filter_d_, location, \
                                                                lidar_rect_enable_params_.enable_map_coor);
                tf2::Quaternion q = ComputeQuaternionFromNormal(stable_director_vector);
                tf2::Matrix3x3 m(q);
                double roll, pitch, yaw;
                m.getRPY(roll, pitch, yaw);
                target.angle = cv::Point3d(pitch, roll, yaw);

                pcl::getMinMax3D(*cloud_plane, cloud_min_point, cloud_max_point);
                x_length = cloud_max_point.x - cloud_min_point.x;
                y_length = cloud_max_point.y - cloud_min_point.y;
                z_length = cloud_max_point.z - cloud_min_point.z;
   
                target.length = x_length;
                target.width = y_length;
                target.height = z_length;

                pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_boundary(new pcl::PointCloud<pcl::PointXYZ>);
                BoundaryExtratction(cloud_plane, cloud_boundary, lidar157_boundary_extraction_param_);
                pcl::getMinMax3D(*cloud_boundary, cloud_min_point, cloud_max_point);
                x_length = cloud_max_point.x - cloud_min_point.x;
                y_length = cloud_max_point.y - cloud_min_point.y;
                z_length = cloud_max_point.z - cloud_min_point.z;
                pcl::compute3DCentroid(*cloud_boundary, centroid);
                ROS_INFO("\033[32mcloud_boundary z min %f z max %f !\033[0m", cloud_min_point.z, cloud_max_point.z);
                
                // 切片对于 宽度大于一个棉包的宽度 向上取整 根据个数分片
                // 切片对于 高度大于一个棉包的高度 向上取整 根据个数分片
                int segment_y_num = static_cast<int>(std::ceil(y_length / filter_segment_cloud_param_.segment_y_length));
                int segment_z_num = static_cast<int>(std::ceil(z_length / filter_segment_cloud_param_.segment_z_cond_length));
                // segment_z_num = 0;
                // 大于一表示至少两层
                std::vector<double> vector_slice_z_value;
                if(segment_z_num > 1)
                {

                    // double slice_y_min_value = cloud_min_point.y + y_length / 4.0;
                    // pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_less_y(new pcl::PointCloud<pcl::PointXYZ>);
                    // for (const auto& point : cloud_boundary->points) 
                    // {
                    //     if(point.y < slice_y_min_value)
                    //     {
                    //         cloud_less_y->points.emplace_back(point);
                    //     }
                    // }
                    // std::sort(cloud_less_y->points.begin(), cloud_less_y->points.end(), CompareByZDescending);
                    // double distance_last_point = cloud_boundary->points[0].y - slice_y_min_value;
                    // int num_count = 0;
                    // for (const auto& point : cloud_boundary->points) 
                    // {
                    //     double distance = point.y - slice_y_min_value;
                    //     if(std::abs(distance_last_point - distance) >= filter_segment_cloud_param_.segement_y_tolerance) 
                    //     {
                    //         if(vector_slice_z_value.empty()) 
                    //         {
                    //             vector_slice_z_value.push_back(point.z); 
                    //         } 
                    //         else 
                    //         {
                    //             bool able_to_insert = true;
                    //             for(const auto & slice_value : vector_slice_z_value)
                    //             {
                    //                 if(std::abs(point.z - slice_value) < filter_segment_cloud_param_.segment_z_length)
                    //                 {
                    //                     able_to_insert = false;
                    //                 }
                    //             }
                    //             if(able_to_insert)
                    //             {
                    //                 vector_slice_z_value.push_back(point.z); 
                    //             } 
                    //         }
                    //     }

                    //     if (num_count == 2) 
                    //     {
                    //         distance_last_point = distance;
                    //         num_count = 0;
                    //     }
                    //     ++num_count;
                    // }
                    double slice_x_min_value = cloud_min_point.x + x_length / 4.0;
                    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_less_x(new pcl::PointCloud<pcl::PointXYZ>);
                    for (const auto& point : cloud_boundary->points) 
                    {
                        if(point.x < slice_x_min_value)
                        {
                            cloud_less_x->points.emplace_back(point);
                        }
                    }
                    std::sort(cloud_less_x->points.begin(), cloud_less_x->points.end(), CompareByZDescending);
                    double distance_last_point = cloud_boundary->points[0].x - slice_x_min_value;
                    int num_count = 0;
                    for (const auto& point : cloud_boundary->points) 
                    {
                        double distance = point.x - slice_x_min_value;
                        if(std::abs(distance_last_point - distance) >= filter_segment_cloud_param_.segement_x_tolerance) 
                        {
                            if(vector_slice_z_value.empty()) 
                            {
                                vector_slice_z_value.push_back(point.z); 
                            } 
                            else 
                            {
                                bool able_to_insert = true;
                                for(const auto & slice_value : vector_slice_z_value)
                                {
                                    if(std::abs(point.z - slice_value) < filter_segment_cloud_param_.segment_z_length)
                                    {
                                        able_to_insert = false;
                                    }
                                }
                                if(able_to_insert)
                                {
                                    vector_slice_z_value.push_back(point.z); 
                                } 
                            }
                        }

                        if (num_count == 2) 
                        {
                            distance_last_point = distance;
                            num_count = 0;
                        }
                        ++num_count;
                    }
                    // vector_slice_z_value 已经是从小到大排序的
                    for(int j = 1; j < vector_slice_z_value.size(); ++j)
                    {
                        ROS_INFO("\033[31mslice point intdex  %d, values %f %f !\033[0m", j, vector_slice_z_value[j-1], vector_slice_z_value[j]);
                        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_segment(new pcl::PointCloud<pcl::PointXYZ>);
                        for(const auto& point : cloud_plane->points)
                        {
                            if(vector_slice_z_value[j-1] <= point.z && point.z <= vector_slice_z_value[j])
                            {
                                cloud_segment->points.emplace_back(point);
                            }
                        }
                        ROS_INFO("\033[31mBefore slice cloud size %d sliced cloud size  %d!\033[0m", \
                                cloud_plane->points.size(), cloud_segment->points.size());
                        if(cloud_segment->points.size() >= 500)
                        {
                            PublishCloudRosMessage<pcl::PointXYZ>(lidar157_slice_pub_, cloud_segment, frame_id_);
                            segment_clouds.emplace_back(cloud_segment);
                            ++segmen_size;
                        }
                        ROS_INFO("\033[31mNew segment_cloud push back! new size %d !\033[0m", segment_clouds.size());
                    }
                    ROS_INFO("\033[31mslice point size  %d !\033[0m", vector_slice_z_value.size());
                }

                if(vector_slice_z_value.size() > 0 && vector_slice_z_value.size() <= 8)
                {
                    visualization_msgs::Marker points;

                    points.header.frame_id = frame_id_;  // 可根据实际情况修改
                    points.header.stamp = ros::Time::now();
                    points.ns = "slice_points_marker";
                    points.id = segment_clouds.size() + i;
                    points.type = visualization_msgs::Marker::POINTS;
                    points.action = visualization_msgs::Marker::ADD;

                    points.scale.x = 0.02;  
                    points.scale.y = 0.02;

                    points.color.r = 0.0f;  
                    points.color.g = 0.0f;
                    points.color.b = 1.0f;
                    points.color.a = 1.0;  

                    for(const auto & slice_value : vector_slice_z_value)
                    {
                        geometry_msgs::Point point;
                        point.x = centroid[0];
                        point.y = centroid[1];
                        point.z = slice_value;
                        points.points.push_back(point);
                    }
                    target_marker_pub_.publish(points);
                    continue;
                }
                *cloud_planes += *target.cloud;
                *cloud_boundarys +=  *cloud_boundary;
                // 初始化最小和最大y轴的点
                pcl::PointXYZ min_y_point, max_y_point;
                min_y_point.y = centroid[1];
                max_y_point.y = centroid[1];
                pcl::PointXYZ min_z_point, max_z_point;
                min_z_point.y = centroid[2];
                max_z_point.y = centroid[2];
                for (const auto& point : cloud_boundary->points) 
                {
                    if (point.y < min_y_point.y) 
                    {
                        min_y_point = point;
                    }
                    if (point.y > max_y_point.y) 
                    {
                        max_y_point = point;
                    }

                    if (point.z < min_y_point.z) 
                    {
                        min_z_point = point;
                    }
                    if (point.z > max_y_point.z) 
                    {
                        max_z_point = point;
                    }
                }

                
                Eigen::Vector3d left_boundary_point;
                left_boundary_point[0] = max_y_point.x; 
                left_boundary_point[1] = max_y_point.y;
                left_boundary_point[2] = centroid[2];

                Eigen::Vector3d right_boundary_point;
                right_boundary_point[0] = min_y_point.x; 
                right_boundary_point[1] = min_y_point.y;
                right_boundary_point[2] = centroid[2];

                Eigen::Vector3d top_boundary_point;
                top_boundary_point[0] = max_z_point.x; 
                top_boundary_point[1] = centroid[1];
                top_boundary_point[2] = max_z_point.z;

                if(lidar_rect_enable_params_.enable_map_coor)
                {
                    Eigen::Affine3d front_axle_to_map_matrix = Eigen::Affine3d::Identity();
                    bool get = ListenTFFindLatestTransformationMatrx(tf_buffer, "map", "front_axle", front_axle_to_map_matrix);
                    if(!get)
                    {
                        ROS_INFO("\033[31mListen TF target %s source %s, failing!!!!!!\033[0m", "map", "front_axle");
                    }
                    left_boundary_point = front_axle_to_map_matrix * left_boundary_point;
                    right_boundary_point = front_axle_to_map_matrix * right_boundary_point;
                    top_boundary_point = front_axle_to_map_matrix * top_boundary_point;
                }


                car_interfaces::Object msg_object;
                msg_object.x = target.pose.x;
                msg_object.y = target.pose.y;
                msg_object.z = target.pose.z;
                location = data_subscriber_->GetCarLocation();
                msg_object.l_x = target.pose.x - location.x;
                msg_object.l_y = target.pose.y - location.y;
                msg_object.l_z = target.pose.z - location.z;
                msg_object.yaw = target.angle.z;
                msg_object.pitch = target.angle.x;
                msg_object.roll = target.angle.y;

                msg_object.degree = msg_object.yaw * 180.0 / M_PI;
                msg_object.distance = std::sqrt(std::pow(msg_object.l_x, 2) + std::pow(msg_object.l_y, 2));
                msg_object.height = target.pose.z;
                msg_object.target_width = target.width;
                msg_object.target_height = target.height;
                msg_object.left_boudary_point.emplace_back(left_boundary_point[0]);
                msg_object.left_boudary_point.emplace_back(left_boundary_point[1]);
                msg_object.left_boudary_point.emplace_back(left_boundary_point[2]);
                msg_object.right_boudary_point.emplace_back(right_boundary_point[0]);
                msg_object.right_boudary_point.emplace_back(right_boundary_point[1]);
                msg_object.right_boudary_point.emplace_back(right_boundary_point[2]);
                msg_object.top_boudary_point.emplace_back(top_boundary_point[0]);
                msg_object.top_boudary_point.emplace_back(top_boundary_point[1]);
                msg_object.top_boudary_point.emplace_back(top_boundary_point[2]);
                PublishMarker(target_plane_norm_vector_pub_, target, q, cv::Point3d(0.4, 0.04, 0.04), \
                                        cv::Point3d(1, 0, 0), visualization_msgs::Marker::ARROW, \
                                        "normal_vector");
                msg.objects.push_back(msg_object);
                
                {
                    visualization_msgs::Marker points;

                    points.header.frame_id = frame_id_;  // 可根据实际情况修改
                    points.header.stamp = ros::Time::now();
                    points.ns = "points_marker";
                    points.id = i;
                    points.type = visualization_msgs::Marker::POINTS;
                    points.action = visualization_msgs::Marker::ADD;

                    points.scale.x = 0.02;  
                    points.scale.y = 0.02;

                    points.color.r = 0.0f;  
                    points.color.g = 1.0f;
                    points.color.b = 0.0f;
                    points.color.a = 1.0;  

                    geometry_msgs::Point left_point, right_point, top_point;
                    left_point.x = left_boundary_point[0];
                    left_point.y = left_boundary_point[1];
                    left_point.z = left_boundary_point[2];

                    right_point.x = right_boundary_point[0];
                    right_point.y = right_boundary_point[1];
                    right_point.z = right_boundary_point[2];

                    top_point.x = top_boundary_point[0];
                    top_point.y = top_boundary_point[1];
                    top_point.z = top_boundary_point[2];

                    points.points.push_back(left_point);
                    points.points.push_back(right_point);
                    points.points.push_back(top_point);
                    target_marker_pub_.publish(points);
                }

                if(debug_mode_)
                {
                    ROS_INFO("\033[33mEuclidean cluster cloud size : %d!\033[0m", segment_clouds[i]->points.size());
                    // ROS_INFO("\033[33mPlane clouds centorid : %f %f %f !\033[0m", centroid[0], centroid[1], centroid[2]);
                    // ROS_INFO("\033[33mPlane clouds angle : %f %f %f !\033[0m", pitch, roll, yaw);
                    // ROS_INFO("\033[33mPlane clouds x y z min max pose : %f %f %f; %f %f %f !\033[0m", \
                    //         cloud_p_min_point.x, cloud_p_min_point.y, cloud_p_min_point.z, \
                    //         cloud_p_max_point.x, cloud_p_max_point.y, cloud_p_max_point.z);
                    // ROS_INFO("\033[33mPlane clouds x y z length : %f %f %f !\033[0m", x_length, y_length, z_length);
                    // ROS_INFO("\033[33mBoundaryExtratction clouds centorid : %f %f %f !\033[0m", centroid1[0], centroid1[1], centroid1[2]);
                    // ROS_INFO("\033[33mBoundaryExtratction clouds x y z min max pose : %f %f %f; %f %f %f !\033[0m", \
                    //         cloud_min_point.x, cloud_min_point.y, cloud_min_point.z, \
                    //         cloud_max_point.x, cloud_max_point.y, cloud_max_point.z);
                    //  ROS_INFO("\033[33mBoundaryExtratction clouds y min max pose : %f %f %f; %f %f %f !\033[0m", \
                    //         min_y_point.x, min_y_point.y, min_y_point.z, \
                    //         max_y_point.x, max_y_point.y, max_y_point.z);
                }
            }

            PublishCloudRosMessage<pcl::PointXYZ>(lidar157_segment_pub_, cloud_targets, frame_id_);
            PublishCloudRosMessage<pcl::PointXYZ>(plane_pub_, cloud_planes, frame_id_);
            if(lidar_rect_enable_params_.enable_map_coor)
            {
                Eigen::Affine3d front_axle_to_map_matrix = Eigen::Affine3d::Identity();
                bool get = ListenTFFindLatestTransformationMatrx(tf_buffer, "map", "front_axle", front_axle_to_map_matrix);
                if(!get)
                {
                    ROS_INFO("\033[31mListen TF target %s source %s, failing!!!!!!\033[0m", "map", "front_axle");
                }
                pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_boundarys_map(new pcl::PointCloud<pcl::PointXYZ>);
                pcl::transformPointCloud(*cloud_boundarys, *cloud_boundarys_map, \
                                        front_axle_to_map_matrix);
                PublishCloudRosMessage<pcl::PointXYZ>(pcl_pub_, cloud_boundarys_map, frame_id_);
            }
            else
                PublishCloudRosMessage<pcl::PointXYZ>(pcl_pub_, cloud_boundarys, frame_id_);
            
            std_msgs::Header header;
            header.stamp = ros::Time::now();  
            header.frame_id = frame_id_;  
            msg.header = header;
            pose_det_pub_.publish(msg);
            int64_t tm1 = gtm();
            ROS_INFO("Pose segment calculate cost time:%ld ms", (tm1 - tm0) / 1000);
        }
        
        // if(!sim_mode_ && algorithm_state_ != TaskType::LOCALTASK)
        //     ROS_INFO("\033[33mWaiting for service enable!\033[0m");
        ros::spinOnce();
        loop_rate.sleep();
    }
}

cv::Point3d PoseDetector::ExtractCorrectCameraExtrinsicParams(const cv::Mat& rotation_matrix) 
{
    double yaw = atan2(rotation_matrix.at<double>(1, 0), rotation_matrix.at<double>(0, 0)); // 从第一列的前两行计算偏航角（Yaw）

    double pitch = asin(-rotation_matrix.at<double>(2, 0)); // 从第三行第一列计算俯仰角（Pitch）

    double roll;
    if (fabs(cos(pitch)) > 0.0001) 
    { 
        // 防止除以零的情况
        roll = atan2(rotation_matrix.at<double>(2, 1), rotation_matrix.at<double>(2, 2)); // 从第三行的后两列计算翻滚角（Roll）
    } 
    else 
    {
        // 当cos(pitch)接近0时（即pitch接近±90度），上面的公式可能不适用，需要特殊处理
        roll = 0; // 或者根据具体情况选择合适的处理方式
    }
    cv::Point3d angle;
    if(lidar_camera_enable_params_.enable_radian)
    {
        angle.x = pitch;
        angle.y = roll;
        angle.z = yaw;
    }
    else
    {
        angle.x = pitch * 180.0 / M_PI;
        angle.y = roll * 180.0 / M_PI;
        angle.z = yaw * 180.0 / M_PI;
    }
    return angle;
}

void PoseDetector::FilterProcess(const pcl::PointCloud<pcl::PointXYZ>::Ptr input, const std::string frame_id)
{
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_temp(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::copyPointCloud(*input, *cloud_temp);

    VoxelGridFilter(cloud_temp, input, lc_voxegrid_params_);
    pcl::copyPointCloud(*input, *cloud_temp);
    if(debug_mode_)
    {
        PublishCloudRosMessage<pcl::PointXYZ>(vox_pub_, input, frame_id);
        ROS_INFO("\033[34mVoxelGridFilter cloud size: %d\033[0m", input->points.size());
    }

    PassThroughFilter(cloud_temp, input, ls_passthrought_y_param_);
    pcl::copyPointCloud(*input, *cloud_temp);
    if(debug_mode_)
    {
        // 计算宽度高度
        pcl::PointXYZ cloud_min_point, cloud_max_point;
        pcl::getMinMax3D (*input, cloud_min_point, cloud_max_point);
        ROS_INFO("\033[34mDistance %fm x range:%f %f, z range :%f %f !\033[0m", ls_passthrought_y_param_.max_d, cloud_max_point.x, cloud_min_point.x, cloud_max_point.z, cloud_min_point.z);
        PublishCloudRosMessage<pcl::PointXYZ>(pass_y_pub_, input, frame_id);
        ROS_INFO("\033[34mPassThroughFilter Y cloud size: %d\033[0m", input->points.size());
    }

    PassThroughFilter(cloud_temp, input, ls_passthrought_z_param_);
    pcl::copyPointCloud(*input, *cloud_temp);
    if(debug_mode_)
    {
        PublishCloudRosMessage<pcl::PointXYZ>(pass_z_pub_, input, frame_id);
        ROS_INFO("\033[34mPassThroughFilter Z cloud size: %d\033[0m", input->points.size());
    }

    PassThroughFilter(cloud_temp, input, ls_passthrought_x_param_);
    pcl::copyPointCloud(*input, *cloud_temp);
    if(debug_mode_)
    {
        PublishCloudRosMessage<pcl::PointXYZ>(pass_x_pub_, input, frame_id);
        ROS_INFO("\033[34mPassThroughFilter X cloud size: %d\033[0m", input->points.size());
    }

    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_ground(new pcl::PointCloud<pcl::PointXYZ>);
    RansacPlaneSegementation(cloud_temp, cloud_ground, input, lc_ground_filter_d_);
    if(debug_mode_)
    {
        PublishCloudRosMessage<pcl::PointXYZ>(ground_pub_, cloud_ground, frame_id);
        PublishCloudRosMessage<pcl::PointXYZ>(unground_pub_, input, frame_id);
        if(lidar_camera_enable_params_.enable_cal)
        {
            if(pcl::io::savePCDFileASCII("/home/jkroly/Jkroly/Code/Truck/TrayDetect/src/lidar_camera_det/config/1.pcd", *input) == -1) 
            {
                PCL_ERROR("Error saving PCD file!\n");
                return;
            }
        }

        ROS_INFO("\033[34mRansacPlaneSegementation cloud size: %d\033[0m", input->points.size());
    }
}

void PoseDetector::VoxelGridFilter(const pcl::PointCloud<pcl::PointXYZ>::Ptr input, \
                                    pcl::PointCloud<pcl::PointXYZ>::Ptr output, \
                                    const VoxelGridParameters& params)
{
    pcl::VoxelGrid<pcl::PointXYZ> sor;
    sor.setInputCloud(input);
    sor.setLeafSize(params.x,params.y, params.z);  
    sor.filter(*output);
}

void PoseDetector::PassThroughFilter(const pcl::PointCloud<pcl::PointXYZ>::Ptr input, \
                                     pcl::PointCloud<pcl::PointXYZ>::Ptr output, \
                                     const PassThroughParameters& params)
{   
    if(debug_mode_)
    {
        ROS_INFO("\033[32mPassThroughFilter param: %s, %f, %f!\033[0m", params.type.c_str(), params.min_d, params.max_d);
    }
    //直通滤波
    pcl::PassThrough<pcl::PointXYZ> pass;
    pass.setInputCloud(input);
    pass.setFilterFieldName(params.type);
    pass.setFilterLimits(params.min_d, params.max_d);
    pass.filter(*output);
}

pcl::ModelCoefficients PoseDetector::RansacPlaneSegementation(const pcl::PointCloud<pcl::PointXYZ>::Ptr input, \
                                                                    pcl::PointCloud<pcl::PointXYZ>::Ptr output, \
                                                                    pcl::PointCloud<pcl::PointXYZ>::Ptr output_noground, \
                                                                    const double ground_filter_d)
{
    pcl::ModelCoefficients coefficients;
    pcl::PointIndices inliers;
        
    // Create the segmentation object
    pcl::SACSegmentation<pcl::PointXYZ> seg;
            
    // Optional
    seg.setOptimizeCoefficients(true);
            
    // Mandatory
    seg.setModelType(pcl::SACMODEL_PLANE);
    seg.setMethodType(pcl::SAC_RANSAC);
    seg.setMaxIterations(1000);
    seg.setDistanceThreshold(ground_filter_d);
            
    seg.setInputCloud(input);
    seg.segment(inliers, coefficients);
    // double pitch_angle = 5.0; // 俯仰角度的波动范围，假设为5度
    Eigen::Vector3f axis = Eigen::Vector3f(0, 0, 1); // 相机坐标系下Z轴方向
    // axis = Eigen::AngleAxisf(pitch_angle * M_PI / 180.0, Eigen::Vector3f::UnitX()) * axis; // 考虑俯仰角度
    seg.setAxis(axis);

            
    pcl::ExtractIndices<pcl::PointXYZ> extract;
    extract.setInputCloud(input);
    extract.setIndices(boost::make_shared<std::vector<int> > (inliers.indices));
    extract.setNegative(false);
    extract.setKeepOrganized(true);
    extract.filter(*output);

    extract.setNegative(true);
    extract.filter(*output_noground);

    return coefficients;
}

void PoseDetector::EuclideanClusterExtraction(const pcl::PointCloud<pcl::PointXYZ>::Ptr input, \
                                std::vector<pcl::PointCloud<pcl::PointXYZ>::Ptr>& segment_clouds, \
                                const EuclideanClusterParams params)
{
    pcl::search::KdTree<pcl::PointXYZ>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZ>);
    tree->setInputCloud(input);

    std::vector<pcl::PointIndices> cluster_indices;
    pcl::EuclideanClusterExtraction<pcl::PointXYZ> ec;
    ec.setClusterTolerance(params.tolerance);
    ec.setMinClusterSize(params.min_size);
    ec.setMaxClusterSize(params.max_size);
    ec.setSearchMethod(tree);
    ec.setInputCloud(input);
    ec.extract(cluster_indices);
    if(debug_mode_)
    {
        ROS_INFO("\033[32mEuclideanClusterExtraction size: %d, params : %d, %f, %f!\033[0m", cluster_indices.size(), params.tolerance, \
                params.min_size, params.max_size);
    }
    for (std::vector<pcl::PointIndices>::const_iterator it = cluster_indices.begin(); it != cluster_indices.end(); ++it)
    {
        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_cluster(new pcl::PointCloud<pcl::PointXYZ>);
        for (std::vector<int>::const_iterator pit = it->indices.begin(); pit != it->indices.end(); pit++)
            cloud_cluster->points.push_back(input->points[*pit]); 

        cloud_cluster->width = cloud_cluster->points.size();
        cloud_cluster->height = 1;
        cloud_cluster->is_dense = true;
        segment_clouds.emplace_back(cloud_cluster);
    }
}

pcl::ModelCoefficients PoseDetector::RansacPlaneSegementation(const pcl::PointCloud<pcl::PointXYZ>::Ptr input, \
                                            pcl::PointCloud<pcl::PointXYZ>::Ptr output, \
                                            const double ground_filter_d)
{
    pcl::ModelCoefficients::Ptr coefficients(new pcl::ModelCoefficients);
    pcl::PointIndices::Ptr inliers(new pcl::PointIndices);

    // 创建分割对象
    pcl::SACSegmentation<pcl::PointXYZ> seg;
    seg.setOptimizeCoefficients(true);
    seg.setModelType(pcl::SACMODEL_PLANE);
    seg.setMethodType(pcl::SAC_RANSAC);
    seg.setDistanceThreshold(ground_filter_d); 
    // 执行分割
    seg.setInputCloud(input);
    seg.segment(*inliers, *coefficients);

   
    pcl::ExtractIndices<pcl::PointXYZ> extract;
    extract.setInputCloud(input);
    extract.setIndices(inliers);
    extract.setNegative(false);  
    extract.filter(*output);
    return *coefficients;
}

void PoseDetector::BoundaryExtratction(const pcl::PointCloud<pcl::PointXYZ>::Ptr input, \
                            pcl::PointCloud<pcl::PointXYZ>::Ptr output, \
                            const BoundaryExtratctionParams params)
{
    pcl::search::KdTree<pcl::PointXYZ>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZ>);
    pcl::PointCloud<pcl::Normal>::Ptr  normals(new  pcl::PointCloud<pcl::Normal>);
    pcl::NormalEstimation<pcl::PointXYZ, pcl::Normal> normalEstimation;
    normalEstimation.setInputCloud(input);
    normalEstimation.setSearchMethod(tree);
    normalEstimation.setRadiusSearch(params.normal_search_radius); 
    normalEstimation.compute(*normals);
    if(debug_mode_)
        ROS_INFO("\033[31m BoundaryExtratction normals : %f, %f, %f !\033[0m", normals->points[0].normal_x, \
                normals->points[0].normal_y, normals->points[0].normal_z);
    pcl::PointCloud<pcl::Boundary>::Ptr boundaries(new pcl::PointCloud<pcl::Boundary>);
    boundaries->resize(input->size()); 
    pcl::BoundaryEstimation<pcl::PointXYZ, pcl::Normal, pcl::Boundary> boundary_estimation; 
    boundary_estimation.setInputCloud(input); 
    boundary_estimation.setInputNormals(normals);
    pcl::search::KdTree<pcl::PointXYZ>::Ptr kdtree_ptr(new pcl::search::KdTree<pcl::PointXYZ>);
    boundary_estimation.setSearchMethod(kdtree_ptr); 
    boundary_estimation.setKSearch(params.search_point_num); 
    boundary_estimation.setAngleThreshold(params.angle_tolerance); 
    boundary_estimation.compute(*boundaries); 
    
    for (size_t i = 0; i < input->size(); i++)
    {
        if (boundaries->points[i].boundary_point != 0)
        {
            output->push_back(input->points[i]);
        }
    }
}

void PoseDetector::SegmentByXAxis(pcl::PointCloud<pcl::PointXYZ>::Ptr input_cloud, 
                    std::vector<pcl::PointCloud<pcl::PointXYZ>::Ptr>& segmented_clouds, 
                    float threshold) 
{
    std::sort(input_cloud->points.begin(), input_cloud->points.end(), [](const pcl::PointXYZ& p1, const pcl::PointXYZ& p2) 
    {
        return p1.x < p2.x;
    });

    pcl::PointCloud<pcl::PointXYZ>::Ptr current_cloud(new pcl::PointCloud<pcl::PointXYZ>);

    for (size_t i = 1; i < input_cloud->points.size(); ++i) 
    {
        const pcl::PointXYZ& prev_point = input_cloud->points[i - 1];
        const pcl::PointXYZ& curr_point = input_cloud->points[i];

        if (fabs(curr_point.x - prev_point.x) > threshold) 
        {
            // 将当前棉包点云保存
            segmented_clouds.push_back(current_cloud);
            // 创建新的点云用于存储下一个棉包
            current_cloud.reset(new pcl::PointCloud<pcl::PointXYZ>);
        }

        current_cloud->points.push_back(curr_point);
    }

    // 最后一个棉包点云也需要保存
    if (!current_cloud->points.empty()) 
    {
        segmented_clouds.push_back(current_cloud);
    }
}

template<typename PointT>
void PoseDetector::PublishCloudRosMessage(const ros::Publisher pub,const typename pcl::PointCloud<PointT>::Ptr cloud, const std::string frame_id)
{   
    sensor_msgs::PointCloud2::Ptr cloud_msg(new sensor_msgs::PointCloud2);
    pcl::toROSMsg(*cloud, *cloud_msg);
    cloud_msg->header.frame_id = frame_id;
    cloud_msg->header.stamp = ros::Time::now();
    pub.publish(cloud_msg);
}

void PoseDetector::PublishMarker(const ros::Publisher pub, const TargetNode target, \
                                        const tf2::Quaternion q, const cv::Point3d size, \
                                        const cv::Point3d color, const unsigned int type, \
                                        const std::string ns)
{
    visualization_msgs::Marker marker;
    marker.header.frame_id = frame_id_;  
    marker.header.stamp = ros::Time::now();
    marker.ns = ns;
    marker.id = target.yolo_result.track_id;
    marker.type = type;
    marker.action = visualization_msgs::Marker::ADD;

    marker.pose.orientation.x = q.x();
    marker.pose.orientation.y = q.y();
    marker.pose.orientation.z = q.z();
    marker.pose.orientation.w = q.w(); 

    if(type == visualization_msgs::Marker::CUBE)
    {
        marker.scale.x = target.length;
        marker.scale.y = target.width;
        marker.scale.z = target.height;
        marker.pose.position.x = target.pose.x + target.length / 2.0 * std::cos(target.angle.z);
        marker.pose.position.y = target.pose.y + target.length / 2.0 * std::sin(target.angle.z);
        marker.pose.position.z = target.pose.z;           
    }
    else
    {
        marker.pose.position.x = target.pose.x; 
        marker.pose.position.y = target.pose.y;
        marker.pose.position.z = target.pose.z;
        marker.scale.x = size.x;
        marker.scale.y = size.y;
        marker.scale.z = size.z;
    }

    marker.color.r = color.x;
    marker.color.g = color.y;
    marker.color.b = color.z;
    marker.color.a = 1.0;
   
    marker.lifetime = ros::Duration(0.1);
    pub.publish(marker);
}

Eigen::Vector3d PoseDetector::ComputerDirectionVector(const std::vector<Eigen::Vector3d>& points)
{
    // 计算质心
    Eigen::Vector3d centroid(0, 0, 0);
    for (const auto& point : points) 
    {
        centroid += point;
    }
    centroid /= points.size();

    // 构建设计矩阵
    Eigen::MatrixXd A(points.size(), 3);
    for (size_t i = 0; i < points.size(); ++i) 
    {
        A(i, 0) = points[i].x() - centroid.x();
        A(i, 1) = points[i].y() - centroid.y();
        A(i, 2) = points[i].z() - centroid.z();
    }

    // 计算协方差矩阵
    Eigen::Matrix3d covariance = A.transpose() * A;

    // 特征值分解
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(covariance);
    Eigen::Vector3d direction = eig.eigenvectors().col(2); // 最大特征值对应的方向

    // 归一化方向向量
    direction.normalize();

    // 确保方向向量一致
    if (direction.x() < 0) 
    {
        direction = -direction;
    }
    return direction;
}

Eigen::Vector3d PoseDetector::ComputerDirectionVector(const pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud, \
                                            const double tolerance, \
                                            const LocationPose loaction, \
                                            const bool map_coor)
{
    //int64_t tm0 = gtm();
    pcl::ModelCoefficients::Ptr coefficients(new pcl::ModelCoefficients);
    pcl::PointIndices::Ptr inliers(new pcl::PointIndices);

    pcl::SACSegmentation<pcl::PointXYZ> seg;
    seg.setOptimizeCoefficients(true);
    seg.setModelType(pcl::SACMODEL_PLANE);
    seg.setMethodType(pcl::SAC_RANSAC);
    seg.setDistanceThreshold(tolerance); 
    seg.setInputCloud(cloud);
    seg.segment(*inliers, *coefficients);

    if (inliers->indices.empty()) 
    {
        return Eigen::Vector3d();
    }

    Eigen::Vector3d normal(coefficients->values[0], coefficients->values[1], coefficients->values[2]);
    double d = coefficients->values[3];
  
    normal.normalize();
    //map
    if (map_coor) 
    {
        double heading = loaction.heading;
        Eigen::Vector3d vehicle_direction(std::cos(heading), std::sin(heading), 0.0);
        double dot_product = normal.dot(vehicle_direction);
        // ROS_INFO("Pose calutate computer direction dot_product:%f !", dot_product);
        if (dot_product < 0) 
        {
            normal = -normal;
        }
    }
    // front_axle
    if (!map_coor && normal.x() < 0) 
    {
        normal = -normal;   
    }
    //int64_t tm1 = gtm();
	//ROS_INFO("Pose calutate computer direction vector cost time:%ld ms", (tm1 - tm0) / 1000); 

    return normal;
}

tf2::Quaternion PoseDetector::ComputeQuaternionFromNormal(const Eigen::Vector3d& normal_vector)
{
    // 归一化法向量
    Eigen::Vector3d n = normal_vector.normalized();
    
    // 定义世界坐标系的z轴
    Eigen::Vector3d x_axis(1.0, 0.0, 0.0);
    
    // 计算点积和叉积
    double dot_product = x_axis.dot(n);
    Eigen::Vector3d cross_product = x_axis.cross(n);
    double cross_norm = cross_product.norm();
    
    tf2::Quaternion q;

    if (cross_norm < 1e-6) 
    {
        // 法向量与z轴平行或反向
        if (dot_product > 0.0) 
        {
            // 同向，无需旋转
            q.setRPY(0, 0, 0);
        } else 
        {
            // 反向，绕x轴旋转180度
            q.setRPY(M_PI, 0.0, 0.0);
        }
    } 
    else 
    {
        // 计算旋转角度
        double angle = std::atan2(cross_norm, dot_product);
        
        // 计算旋转轴
        Eigen::Vector3d rotation_axis = cross_product / cross_norm;
        
        // 设置四元数
        q.setRotation(tf2::Vector3(rotation_axis.x(), rotation_axis.y(), rotation_axis.z()), angle);
    }
    
    return q;
}

float PoseDetector::ObjectDistanceToOrigin(const car_interfaces::Object& obj)
{
    return std::sqrt(obj.x * obj.x + obj.y * obj.y);
}

bool PoseDetector::CompareByVector4fY(const Eigen::Vector4f& a, const Eigen::Vector4f& b)
{
    return a[1] < b[1];
}

bool PoseDetector::CompareByVector4fZ(const Eigen::Vector4f& a, const Eigen::Vector4f& b)
{
    return a[2] < b[2];
}

bool PoseDetector::CompareByZDescending(const pcl::PointXYZ& a, const pcl::PointXYZ& b)
{
    return a.z > b.z;
}

SensorData PoseDetector::ProcessSensorData(const SensorData fork_head_sensor_data)
{
    SensorData sensor_data;
    sensor_data.pitch_trip = fork_head_sensor_data.pitch_trip;
    sensor_data.height_unit = fork_head_sensor_data.height_unit;
    double median_trip = fork_head_sensor_data.pitch_trip / 3.00 * 2.00;

    //给的是 0-1667反馈值 mm  然后往前6度 往后12度   0-6度 负值  0-12度正值
    if(fork_head_sensor_data.pitch < median_trip)
    {
        sensor_data.pitch = -(median_trip- fork_head_sensor_data.pitch) / median_trip * 12.00 / 180.00 * M_PI;
    }

    if(fork_head_sensor_data.pitch > median_trip)
    {
        sensor_data.pitch = (fork_head_sensor_data.pitch - median_trip) / (fork_head_sensor_data.pitch_trip - median_trip) * 6.00 / 180.00 * M_PI;
    }

    if(std::abs(fork_head_sensor_data.pitch - median_trip) <= 2)
    {
        sensor_data.pitch = 0;
    }

    if(fork_head_sensor_data.pitch < 0)
    {
        sensor_data.pitch = 0;
    }

    sensor_data.height = fork_head_sensor_data.height / fork_head_sensor_data.height_unit;

    if(fork_head_sensor_data.height == 0)
    {
        sensor_data.height = 0;
    }
    return sensor_data;
}

Eigen::Affine3d PoseDetector::EigenMatrixCombinedWithSensorData(const Eigen::Affine3d basic_eigen_matrix, const SensorData sensor_data)
{
    Eigen::Affine3d comined_eigen_matrix;
    Eigen::Matrix3d rotation_matrix = Eigen::Matrix3d::Identity();
    rotation_matrix = Eigen::AngleAxisd(sensor_data.pitch, Eigen::Vector3d::UnitY());
    comined_eigen_matrix.linear() = rotation_matrix * basic_eigen_matrix.linear();
    Eigen::Vector3d translation = basic_eigen_matrix.translation();
    translation[2] += sensor_data.height;  // 根据高度调整 z 轴的平移
    comined_eigen_matrix.translation() = translation;
    return comined_eigen_matrix;
}

Eigen::Affine3d PoseDetector::TfTransformToEigen(const geometry_msgs::TransformStamped& transformStamped) 
{
    Eigen::Affine3d transformation_matrix;

    // 提取平移部分
    transformation_matrix.translation() << transformStamped.transform.translation.x,
                                          transformStamped.transform.translation.y,
                                          transformStamped.transform.translation.z;

    // 提取旋转部分（四元数）
    Eigen::Quaterniond quaternion(transformStamped.transform.rotation.w,
                                  transformStamped.transform.rotation.x,
                                  transformStamped.transform.rotation.y,
                                  transformStamped.transform.rotation.z);

    // 将四元数转换为旋转矩阵
    transformation_matrix.linear() = quaternion.toRotationMatrix();

    return transformation_matrix;
}

void PoseDetector::PrintTransformStamped(const geometry_msgs::TransformStamped& transformStamped) 
{
    ROS_INFO("Header:");
    ROS_INFO("  Seq: %d", transformStamped.header.seq);
    ROS_INFO("  Stamp: %f", transformStamped.header.stamp.toSec());
    ROS_INFO("  Frame ID: %s", transformStamped.header.frame_id.c_str());
    
    ROS_INFO("Child Frame ID: %s", transformStamped.child_frame_id.c_str());
    
    ROS_INFO("Translation:");
    ROS_INFO("  x: %f", transformStamped.transform.translation.x);
    ROS_INFO("  y: %f", transformStamped.transform.translation.y);
    ROS_INFO("  z: %f", transformStamped.transform.translation.z);
    
    ROS_INFO("Rotation:");
    ROS_INFO("  x: %f", transformStamped.transform.rotation.x);
    ROS_INFO("  y: %f", transformStamped.transform.rotation.y);
    ROS_INFO("  z: %f", transformStamped.transform.rotation.z);
    ROS_INFO("  w: %f", transformStamped.transform.rotation.w);
}

Eigen::Affine3d PoseDetector::GetTransformationMatrixFromMap(const std::map<std::string, Eigen::Affine3d> map, const std::string& frame_id) 
{
    if (map.find(frame_id) != map.end()) 
    {
        return map.at(frame_id);
    } 
    else 
    {
        return Eigen::Affine3d::Identity();
    }
}

bool PoseDetector::ListenTFFindLatestTransformationMatrx(const tf2_ros::Buffer& tf_buffer, \
                                                const std::string target, \
                                                const std::string source, \
                                                Eigen::Affine3d& matrix)
{
    bool get = true;
    geometry_msgs::TransformStamped transformStamped;
    try 
    {
        transformStamped = tf_buffer.lookupTransform(target, source, ros::Time(0));
    } catch (tf2::TransformException &exception) 
    {
        ROS_WARN("%s; retrying...", exception.what());
        get = false;
    }
    matrix = TfTransformToEigen(transformStamped);
    return get;
}

bool PoseDetector::HandleCameraTaskCallBack(car_interfaces::CameraTask::Request &req, car_interfaces::CameraTask::Response &res)
{
    algorithm_state_ = req.data;
    if(algorithm_state_ == TaskType::LOCALTASK)
    {
        enable_bales_num_call_once_ = false;
        enable_fusion_det_task_call_once_ = true;
        //enable_four_bales_catch_task_call_once_ = true;
    }
    else if (algorithm_state_ == TaskType::FOURBALESCATCHTASK)
    {
        enable_four_bales_catch_task_call_once_ = true;
    }
    // 根据请求设置响应
    res.success = true; // 或者根据处理结果设置为 false
    res.message = "Camera task processed successfully.";

    return true; // 返回成功
}

void PoseDetector::PubCameraLidarTf()
{
    const int frequency = 10;  
    std::chrono::milliseconds interval(1000 / frequency);
    while (running_) 
    {
        SensorData fork_head_sensor_data =  data_subscriber_->GetCarOriData();
        if(debug_mode_)
            std::cout << "Sensor data origin " << fork_head_sensor_data.pitch << " " << fork_head_sensor_data.height << std::endl;
        if(fork_head_sensor_data == SensorData())
        {
            ROS_WARN("Waiting for can feedback!!!!!!!!");
            return;
        }
        // tf publish camera lslidar
        {
            // camera
            {
                geometry_msgs::TransformStamped camera_2_rslidar_transformStamped;
                
                fork_head_sensor_data = ProcessSensorData(fork_head_sensor_data);
                if(debug_mode_)
                    std::cout << "Sensor data process " << fork_head_sensor_data.pitch << " " << fork_head_sensor_data.height << std::endl;
                Eigen::Affine3d camera_to_sensor_data_transformation_matrix = EigenMatrixCombinedWithSensorData(\
                                                camera_to_rslidar_transformation_matrix_, fork_head_sensor_data);

                camera_2_rslidar_transformStamped.header.stamp = ros::Time::now();
                camera_2_rslidar_transformStamped.header.frame_id = "rslidar";  // 机器人底盘坐标系
                camera_2_rslidar_transformStamped.child_frame_id = "camera"; // 相机坐标系

                // 设置动态的平移（可以根据需要实时更新位置）
                camera_2_rslidar_transformStamped.transform.translation.x = camera_to_sensor_data_transformation_matrix.translation().x();
                camera_2_rslidar_transformStamped.transform.translation.y = camera_to_sensor_data_transformation_matrix.translation().y();
                camera_2_rslidar_transformStamped.transform.translation.z = camera_to_sensor_data_transformation_matrix.translation().z();
                Eigen::Quaterniond camera_2_rslidar_quat(camera_to_sensor_data_transformation_matrix.rotation());
                // 设置动态的旋转（四元数表示，可以根据需要实时更新姿态）
                camera_2_rslidar_transformStamped.transform.rotation.x = camera_2_rslidar_quat.x();
                camera_2_rslidar_transformStamped.transform.rotation.y = camera_2_rslidar_quat.y();
                camera_2_rslidar_transformStamped.transform.rotation.z = camera_2_rslidar_quat.z();
                camera_2_rslidar_transformStamped.transform.rotation.w = camera_2_rslidar_quat.w();
                tf2_broadcaster_.sendTransform(camera_2_rslidar_transformStamped);
            }

            // lslidar
            {
                geometry_msgs::TransformStamped lslidar_2_rslidar_transformStamped;
                // 根据高度俯仰传感器来补偿旋转平移矩阵
                Eigen::Affine3d lidar_to_sensor_data_transformation_matrix = EigenMatrixCombinedWithSensorData(\
                                            lslidar_to_rslidar_transformation_matrix_, fork_head_sensor_data);
                lslidar_2_rslidar_transformStamped.header.stamp = ros::Time::now();
                lslidar_2_rslidar_transformStamped.header.frame_id = "rslidar";  
                lslidar_2_rslidar_transformStamped.child_frame_id = "lslidar"; 
                map_frame_id_eigen_matrix_.insert(std::pair<std::string, Eigen::Affine3d>("lslidar_rslidar", lidar_to_sensor_data_transformation_matrix));

                // 设置动态的平移（可以根据需要实时更新位置）
                lslidar_2_rslidar_transformStamped.transform.translation.x = lidar_to_sensor_data_transformation_matrix.translation().x();
                lslidar_2_rslidar_transformStamped.transform.translation.y = lidar_to_sensor_data_transformation_matrix.translation().y();
                lslidar_2_rslidar_transformStamped.transform.translation.z = lidar_to_sensor_data_transformation_matrix.translation().z();
                // 提取旋转矩阵并转换为四元数
                Eigen::Quaterniond lslidar_2_rslidar_quat(lidar_to_sensor_data_transformation_matrix.rotation());
                // 设置动态的旋转（四元数表示，可以根据需要实时更新姿态）
                lslidar_2_rslidar_transformStamped.transform.rotation.x = lslidar_2_rslidar_quat.x();
                lslidar_2_rslidar_transformStamped.transform.rotation.y = lslidar_2_rslidar_quat.y();
                lslidar_2_rslidar_transformStamped.transform.rotation.z = lslidar_2_rslidar_quat.z();
                lslidar_2_rslidar_transformStamped.transform.rotation.w = lslidar_2_rslidar_quat.w();
                tf2_broadcaster_.sendTransform(lslidar_2_rslidar_transformStamped);  
            }

            // lidar157
            {
                geometry_msgs::TransformStamped lidar157_2_rslidar_transformStamped;
                // 根据高度俯仰传感器来补偿旋转平移矩阵
                Eigen::Affine3d lidar_to_sensor_data_transformation_matrix = EigenMatrixCombinedWithSensorData(\
                                            lidar157_to_rslidar_transformation_matrix_, fork_head_sensor_data);
                lidar157_2_rslidar_transformStamped.header.stamp = ros::Time::now();
                lidar157_2_rslidar_transformStamped.header.frame_id = "rslidar";  
                lidar157_2_rslidar_transformStamped.child_frame_id = "lidar157"; 
                map_frame_id_eigen_matrix_.insert(std::pair<std::string, Eigen::Affine3d>("lidar157_rslidar", lidar_to_sensor_data_transformation_matrix));

                // 设置动态的平移（可以根据需要实时更新位置）
                lidar157_2_rslidar_transformStamped.transform.translation.x = lidar_to_sensor_data_transformation_matrix.translation().x();
                lidar157_2_rslidar_transformStamped.transform.translation.y = lidar_to_sensor_data_transformation_matrix.translation().y();
                lidar157_2_rslidar_transformStamped.transform.translation.z = lidar_to_sensor_data_transformation_matrix.translation().z();
                // 提取旋转矩阵并转换为四元数
                Eigen::Quaterniond lidar157_2_rslidar_quat(lidar_to_sensor_data_transformation_matrix.rotation());
                // 设置动态的旋转（四元数表示，可以根据需要实时更新姿态）
                lidar157_2_rslidar_transformStamped.transform.rotation.x = lidar157_2_rslidar_quat.x();
                lidar157_2_rslidar_transformStamped.transform.rotation.y = lidar157_2_rslidar_quat.y();
                lidar157_2_rslidar_transformStamped.transform.rotation.z = lidar157_2_rslidar_quat.z();
                lidar157_2_rslidar_transformStamped.transform.rotation.w = lidar157_2_rslidar_quat.w();
                tf2_broadcaster_.sendTransform(lidar157_2_rslidar_transformStamped);  
            }
        } 
        std::this_thread::sleep_for(interval);
    }
}
