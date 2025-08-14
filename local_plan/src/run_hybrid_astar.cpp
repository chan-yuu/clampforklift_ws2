/*
 * @Author: CYUN && cyun@tju.enu.cn
 * @Date: 2024-09-24 10:46:16
 * @LastEditors: CYUN && cyun@tju.enu.cn
 * @LastEditTime: 2024-09-25 20:59:57
 * @FilePath: /lidar_camera_det/home/nvidia/clamp_forklift_ws/src/local_plan/src/run_hybrid_astar.cpp
 * @Description: 
 * 
 * Copyright (c) 2024 by Tianjin University, All Rights Reserved. 
 */
#include "hybrid_a_star/hybrid_a_star_flow.h"
#include "3rd/backward.hpp"
#include <ros/ros.h>

namespace backward {
backward::SignalHandling sh;
}

int main(int argc, char **argv) {
    ros::init(argc, argv, "local_hybrid_astar");
    ros::NodeHandle node_handle;

    HybridAStarFlow kinodynamic_astar_flow(node_handle);
    ros::Rate rate(10);

    while (ros::ok()) {
        ros::spinOnce();
        kinodynamic_astar_flow.Run();
        rate.sleep();
    }
    ros::shutdown();
    return 0;
}