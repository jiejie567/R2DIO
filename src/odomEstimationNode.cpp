//ros lib
#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#include <sensor_msgs/PointCloud2.h>
#include <ros/ros.h>
#include <sensor_msgs/Imu.h>
#include <geometry_msgs/PoseStamped.h>
#include <tf/transform_datatypes.h>
#include <tf/transform_broadcaster.h>

//pcl lib
#include <pcl_conversions/pcl_conversions.h>

//std lib
#include <chrono>
#include <thread>
#include <mutex>
#include "sensorSync.h"
#include <condition_variable>
#include "odomEstimationClass.h"
#include "utils.h"

ros::Publisher pub_odom;
OdomEstimationClass odom_estimator;

std::condition_variable con;
std::mutex sensor_lock;
r2dio::SensorSync sensors;
bool stopping = false;

void imuCallback(const sensor_msgs::ImuConstPtr& msg) {
    std::lock_guard<std::mutex> lock(sensor_lock);
    if (!sensors.pushImu(msg)) {
        ROS_WARN_THROTTLE(1.0, "Discarding duplicate or out-of-order IMU message");
        return;
    }
    con.notify_one();
}

void edgeCloudHandler(const sensor_msgs::PointCloud2ConstPtr& msg) {
    std::lock_guard<std::mutex> lock(sensor_lock);
    sensors.pushEdge(msg);
    con.notify_one();
}

void planeCloudHandler(const sensor_msgs::PointCloud2ConstPtr& msg) {
    std::lock_guard<std::mutex> lock(sensor_lock);
    sensors.pushPlane(msg);
    con.notify_one();
}

void integrateImu(const r2dio::SensorFrame& frame) {
    ros::Time last_time = frame.previous;
    std::vector<double> dt_arr;
    std::vector<Eigen::Vector3d> acc_arr, gyr_arr;
    for (const auto& imu : frame.imu) {
        const double dt = (imu->header.stamp - last_time).toSec();
        last_time = imu->header.stamp;
        if (dt > 0.1)
            ROS_WARN("IMU time error");
        dt_arr.push_back(dt);
        const auto& a = imu->linear_acceleration;
        const auto& w = imu->angular_velocity;
        acc_arr.emplace_back(a.x, a.y, a.z);
        gyr_arr.emplace_back(w.x, w.y, w.z);
    }
    const ros::Time stamp = frame.edge->header.stamp;
    if (last_time < stamp) {
        // Hold the last measurement through the remaining fraction of the frame.
        dt_arr.push_back((stamp - last_time).toSec());
        acc_arr.push_back(acc_arr.back());
        gyr_arr.push_back(gyr_arr.back());
    }
    odom_estimator.addImuPreintegration(dt_arr, acc_arr, gyr_arr);
}

void odom_estimation() {
    while (true) {
        r2dio::SensorFrame frame;
        {
            std::unique_lock<std::mutex> lock(sensor_lock);
            con.wait(lock, [&] { return stopping || sensors.pop(frame); });
            if (stopping)
                return;
        }
        const ros::Time stamp = frame.edge->header.stamp;
        pcl::PointCloud<pcl::PointXYZRGBL>::Ptr edge(new pcl::PointCloud<pcl::PointXYZRGBL>());
        pcl::PointCloud<pcl::PointXYZRGBL>::Ptr plane(new pcl::PointCloud<pcl::PointXYZRGBL>());
        pcl::fromROSMsg(*frame.edge, *edge);
        pcl::fromROSMsg(*frame.plane, *plane);

        if (frame.first) {
            odom_estimator.initMapWithPoints(edge, plane);
            ROS_INFO("system started!");
        } else {
            integrateImu(frame);
            odom_estimator.addLidarFeature(edge, plane);
            if (!odom_estimator.is_initialized) {
                if (odom_estimator.initialize())
                    ROS_INFO("system initialized!");
            } else {
                static TicToc timer("odom estimation");
                timer.tic();
                odom_estimator.optimize();
                timer.toc(100);
            }
        }
        Eigen::Quaterniond q_current = Utils::so3Toq(odom_estimator.pose_r_arr.back());
        Eigen::Vector3d t_current = odom_estimator.pose_t_arr.back();
        static tf::TransformBroadcaster br;
        tf::Transform transform;
        transform.setOrigin(tf::Vector3(t_current.x(), t_current.y(), t_current.z()));
        tf::Quaternion q(q_current.x(),q_current.y(),q_current.z(),q_current.w());
        transform.setRotation(q);
        br.sendTransform(tf::StampedTransform(transform, stamp, "map", "odom"));

        // publish odometry
        nav_msgs::Odometry fusionOdometry;
        fusionOdometry.header.frame_id = "map"; 
        fusionOdometry.child_frame_id = "odom"; 
        fusionOdometry.header.stamp = stamp;
        fusionOdometry.pose.pose.orientation.x = q_current.x();
        fusionOdometry.pose.pose.orientation.y = q_current.y();
        fusionOdometry.pose.pose.orientation.z = q_current.z();
        fusionOdometry.pose.pose.orientation.w = q_current.w();
        fusionOdometry.pose.pose.position.x = t_current.x();
        fusionOdometry.pose.pose.position.y = t_current.y();
        fusionOdometry.pose.pose.position.z = t_current.z();
        pub_odom.publish(fusionOdometry);
    }
}

int main(int argc, char **argv) {

    ros::init(argc, argv, "odom_estimation_node");
    ros::NodeHandle nh("~");
    
    std::string file_path;
    nh.getParam("/file_path", file_path); 
    try {
        odom_estimator.init(file_path);
    } catch (const std::exception& e) {
        ROS_FATAL("Cannot initialize R2DIO: %s", e.what());
        return 1;
    }

    ros::Subscriber sub_imu = nh.subscribe<sensor_msgs::Imu>(odom_estimator.imu_param.imu_topic, 100, imuCallback);
    ros::Subscriber sub_edge_cloud = nh.subscribe<sensor_msgs::PointCloud2>("/laser_cloud_line", 100, edgeCloudHandler);
    ros::Subscriber sub_plane_cloud = nh.subscribe<sensor_msgs::PointCloud2>("/laser_cloud_plane", 100,
                                                                             planeCloudHandler);
    pub_odom = nh.advertise<nav_msgs::Odometry>("/odom", 100);

    std::thread odom_estimation_process{odom_estimation};

    ros::spin();
    {
        std::lock_guard<std::mutex> lock(sensor_lock);
        stopping = true;
    }
    con.notify_one();
    odom_estimation_process.join();

    return 0;
}
