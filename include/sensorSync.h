#pragma once

#include <queue>
#include <vector>
#include <sensor_msgs/Imu.h>
#include <sensor_msgs/PointCloud2.h>

namespace r2dio {

struct SensorFrame {
    sensor_msgs::PointCloud2ConstPtr edge, plane;
    std::vector<sensor_msgs::ImuConstPtr> imu;
    ros::Time previous;
    bool first;
};

// Callers hold the same mutex for all pushes and pops.
class SensorSync {
public:
    bool pushImu(const sensor_msgs::ImuConstPtr& msg) {
        if ((!imu_.empty() && msg->header.stamp <= imu_.back()->header.stamp) ||
            (started_ && msg->header.stamp <= previous_))
            return false;
        imu_.push(msg);
        return true;
    }

    void pushEdge(const sensor_msgs::PointCloud2ConstPtr& msg) { edges_.push(msg); }
    void pushPlane(const sensor_msgs::PointCloud2ConstPtr& msg) { planes_.push(msg); }

    bool pop(SensorFrame& frame) {
        while (!edges_.empty() && !planes_.empty() && !imu_.empty()) {
            const ros::Time stamp = edges_.front()->header.stamp;
            const ros::Time plane_stamp = planes_.front()->header.stamp;
            if (stamp < plane_stamp) {
                edges_.pop();
                continue;
            }
            if (plane_stamp < stamp) {
                planes_.pop();
                continue;
            }
            if (imu_.back()->header.stamp < stamp)
                return false;  // Wait for IMU coverage through the frame.

            const auto edge = edges_.front();
            const auto plane = planes_.front();
            edges_.pop();
            planes_.pop();
            // Before startup require an IMU at or before the frame. Afterwards
            // keep the last accepted timestamp until there is a usable interval.
            if (imu_.front()->header.stamp > stamp || (started_ && stamp <= previous_))
                continue;
            // A single integration step gives a singular position/velocity
            // covariance. Keep that sample for the next image.
            if (started_ && imu_.front()->header.stamp == stamp)
                continue;

            frame.edge = edge;
            frame.plane = plane;
            frame.first = !started_;
            frame.previous = previous_;
            frame.imu.clear();
            while (!imu_.empty() && imu_.front()->header.stamp <= stamp) {
                if (started_)
                    frame.imu.push_back(imu_.front());
                imu_.pop();
            }
            previous_ = stamp;
            started_ = true;
            return true;
        }
        return false;
    }

private:
    std::queue<sensor_msgs::ImuConstPtr> imu_;
    std::queue<sensor_msgs::PointCloud2ConstPtr> edges_, planes_;
    bool started_ = false;
    ros::Time previous_;
};

}  // namespace r2dio
