// Author of SSL_SLAM3: Wang Han 
// Email wh200720041@gmail.com
// Homepage https://wanghan.pro

//c++ lib
#include <cmath>
#include <vector>
#include <mutex>
#include <queue>
#include <thread>
#include <chrono>

//ros lib
#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <nav_msgs/Odometry.h>
#include <tf/transform_datatypes.h>
#include <tf/transform_broadcaster.h>

//pcl lib
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

//local lib
#include "laserMappingClass.h"
#include "param.h"
#include "utils.h"

LaserMappingClass laserMapping;
std::mutex mutex_lock;
std::queue<nav_msgs::OdometryConstPtr> odometryBuf;
std::queue<sensor_msgs::PointCloud2ConstPtr> pointCloudBuf;
Eigen::Isometry3d last_pose = Eigen::Isometry3d::Identity();
ros::Publisher map_pub;
void odomCallback(const nav_msgs::Odometry::ConstPtr &msg)
{
    std::lock_guard<std::mutex> guard(mutex_lock);
    odometryBuf.push(msg);
}

void velodyneHandler(const sensor_msgs::PointCloud2ConstPtr &laserCloudMsg)
{
    std::lock_guard<std::mutex> guard(mutex_lock);
    pointCloudBuf.push(laserCloudMsg);
}


int update_count = 0;
int frame_id=0;
void laser_mapping(){
    while (ros::ok()) {
        sensor_msgs::PointCloud2ConstPtr cloud;
        nav_msgs::OdometryConstPtr odom;
        {
            std::lock_guard<std::mutex> guard(mutex_lock);
            while (!odometryBuf.empty() && !pointCloudBuf.empty()) {
                const auto cloud_time = pointCloudBuf.front()->header.stamp;
                const auto odom_time = odometryBuf.front()->header.stamp;
                if (cloud_time < odom_time) {
                    pointCloudBuf.pop();
                } else if (odom_time < cloud_time) {
                    odometryBuf.pop();
                } else {
                    cloud = pointCloudBuf.front();
                    odom = odometryBuf.front();
                    pointCloudBuf.pop();
                    odometryBuf.pop();
                    break;
                }
            }
        }
        if (cloud) {
            pcl::PointCloud<pcl::PointXYZRGB>::Ptr pointcloud_in(new pcl::PointCloud<pcl::PointXYZRGB>());
            pcl::fromROSMsg(*cloud, *pointcloud_in);
            const ros::Time pointcloud_time = cloud->header.stamp;
            const Eigen::Isometry3d current_pose = Utils::odomToEigen(odom);

            update_count++;
            Eigen::Isometry3d delta_transform = last_pose.inverse() * current_pose;
            double displacement = delta_transform.translation().squaredNorm();
            Eigen::Quaterniond q_temp(delta_transform.linear());
            double angular_change = 2 * acos(q_temp.w());

            if(displacement>0.2 || angular_change>15 / 180.0 * M_PI){
                // ROS_INFO("update map %f,%f",displacement,angular_change * M_PI / 180.0);
                last_pose = current_pose;
                static TicToc timer("laser mapping");
                timer.tic();
                laserMapping.updateCurrentPointsToMap(pointcloud_in,current_pose);
                timer.toc(5);
                pcl::PointCloud<pcl::PointXYZRGB>::Ptr pc_map = laserMapping.getMap();
                sensor_msgs::PointCloud2 PointsMsg;
                pcl::toROSMsg(*pc_map, PointsMsg);
                PointsMsg.header.stamp = pointcloud_time;
                PointsMsg.header.frame_id = "map";
                map_pub.publish(PointsMsg); 
            }else if(update_count%100==20){
                pcl::PointCloud<pcl::PointXYZRGB>::Ptr pc_map = laserMapping.getMap();
                sensor_msgs::PointCloud2 PointsMsg;
                pcl::toROSMsg(*pc_map, PointsMsg);
                PointsMsg.header.stamp = pointcloud_time;
                PointsMsg.header.frame_id = "map";
                map_pub.publish(PointsMsg); 
            }

        }
        //sleep 2 ms every time
        std::chrono::milliseconds dura(2);
        std::this_thread::sleep_for(dura);
    }
}

int main(int argc, char **argv)
{
    ros::init(argc, argv, "main");
    ros::NodeHandle nh;

    std::string file_path;
    nh.getParam("/file_path", file_path); 
    try {
        laserMapping.init(file_path);
    } catch (const std::exception& e) {
        ROS_FATAL("Cannot initialize R2DIO: %s", e.what());
        return 1;
    }
    last_pose.translation().x() = 10;
    ros::Subscriber subLaserCloud = nh.subscribe<sensor_msgs::PointCloud2>("/laser_cloud_filtered", 100, velodyneHandler);
    ros::Subscriber subOdometry = nh.subscribe<nav_msgs::Odometry>("/odom", 100, odomCallback);

    map_pub = nh.advertise<sensor_msgs::PointCloud2>("/map", 100);
    std::thread laser_mapping_process{laser_mapping};

    ros::spin();
    laser_mapping_process.join();

    return 0;
}
