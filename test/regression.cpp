#include <gtest/gtest.h>
#include <limits>
#include "laserProcessingClass.h"
#include "odomEstimationClass.h"
#include "sensorSync.h"

namespace {
template<class Message>
typename Message::ConstPtr atTime(uint32_t ns) {
    typename Message::Ptr msg(new Message());
    msg->header.stamp = ros::Time(1700000000, ns);
    return msg;
}

void pushPair(r2dio::SensorSync& sync, uint32_t ns) {
    sync.pushEdge(atTime<sensor_msgs::PointCloud2>(ns));
    sync.pushPlane(atTime<sensor_msgs::PointCloud2>(ns));
}

TEST(SensorSync, WaitsForCoverageAndDiscardsUnmatchedImages) {
    r2dio::SensorSync sync;
    r2dio::SensorFrame frame;
    pushPair(sync, 5);
    sync.pushEdge(atTime<sensor_msgs::PointCloud2>(9));
    pushPair(sync, 11);
    ASSERT_TRUE(sync.pushImu(atTime<sensor_msgs::Imu>(10)));
    EXPECT_FALSE(sync.pop(frame));
    ASSERT_TRUE(sync.pushImu(atTime<sensor_msgs::Imu>(12)));
    ASSERT_TRUE(sync.pop(frame));
    EXPECT_TRUE(frame.first);
    EXPECT_EQ(11u, frame.edge->header.stamp.nsec);
    EXPECT_EQ(frame.edge->header.stamp, frame.plane->header.stamp);
}

TEST(SensorSync, PreservesSamplesAcrossGapsAndRejectsOldImu) {
    r2dio::SensorSync sync;
    r2dio::SensorFrame frame;
    pushPair(sync, 10);
    sync.pushImu(atTime<sensor_msgs::Imu>(10));
    ASSERT_TRUE(sync.pop(frame));
    EXPECT_FALSE(sync.pushImu(atTime<sensor_msgs::Imu>(10)));
    sync.pushImu(atTime<sensor_msgs::Imu>(20));
    EXPECT_FALSE(sync.pushImu(atTime<sensor_msgs::Imu>(19)));
    pushPair(sync, 15);
    pushPair(sync, 20);
    EXPECT_FALSE(sync.pop(frame));
    pushPair(sync, 30);
    sync.pushImu(atTime<sensor_msgs::Imu>(30));
    ASSERT_TRUE(sync.pop(frame));
    EXPECT_FALSE(frame.first);
    EXPECT_EQ(10u, frame.previous.nsec);
    ASSERT_EQ(2u, frame.imu.size());
    EXPECT_EQ(20u, frame.imu.front()->header.stamp.nsec);
    EXPECT_EQ(30u, frame.imu.back()->header.stamp.nsec);
}

TEST(EdgeFactor, ExactMatchHasFiniteJacobian) {
    LidarEdgeFactor factor(Eigen::Vector3d::Zero(), Eigen::Vector3d::UnitX(),
                           -Eigen::Vector3d::UnitX(), 0.01);
    double state[15] = {};
    const double* params[] = {state};
    double residual, jacobian[15];
    double* jacobians[] = {jacobian};
    ASSERT_TRUE(factor.Evaluate(params, &residual, jacobians));
    EXPECT_DOUBLE_EQ(0.0, residual);
    for (double x : jacobian)
        EXPECT_DOUBLE_EQ(0.0, x);
}

TEST(Depth, MetresAndMillimetresProduceMetricFeatures) {
    for (double scale : {1.0, 1000.0}) {
        LaserProcessingClass processing;
        std::string config = R2DIO_TEST_CONFIG;
        processing.init(config);
        processing.lidar_param.camera_factor = scale;
        cv::Mat color(160, 240, CV_8UC3, cv::Scalar::all(0));
        cv::rectangle(color, cv::Rect(20, 20, 190, 110), cv::Scalar::all(255), -1);
        cv::Mat depth(color.size(), CV_32FC1, cv::Scalar(2.0 * scale));
        depth.at<float>(0, 0) = 0.0f;
        depth.at<float>(0, 1) = std::numeric_limits<float>::quiet_NaN();
        using Cloud = pcl::PointCloud<pcl::PointXYZRGBL>;
        Cloud::Ptr lines(new Cloud), planes(new Cloud);
        pcl::PointCloud<pcl::PointXYZRGB>::Ptr dense(new pcl::PointCloud<pcl::PointXYZRGB>);
        processing.featureExtraction(color, depth, lines, planes, dense);
        ASSERT_EQ(depth.total() - 2, dense->size());
        EXPECT_FLOAT_EQ(2.0f, dense->front().z);
        for (auto cloud : {lines, planes}) {
            ASSERT_FALSE(cloud->empty());
            ASSERT_GT(cloud->front().x, 0.0f);
            const size_t start = 1 + static_cast<size_t>(cloud->front().x);
            ASSERT_GT(cloud->size(), start);
            EXPECT_FLOAT_EQ(2.0f, cloud->at(start).z);
        }
    }
}

TEST(Odometry, RejectsTruncatedFeatureHeadersAndEmptyImu) {
    OdomEstimationClass estimator;
    using Cloud = pcl::PointCloud<pcl::PointXYZRGBL>;
    Cloud::Ptr lines(new Cloud), planes(new Cloud);
    pcl::PointXYZRGBL header;
    header.x = 3;
    lines->push_back(header);
    header.x = std::numeric_limits<float>::quiet_NaN();
    planes->push_back(header);
    estimator.addLidarFeature(lines, planes);
    EXPECT_TRUE(lines->empty());
    EXPECT_TRUE(planes->empty());
    EXPECT_THROW(estimator.addImuPreintegration({}, {}, {}), std::invalid_argument);
    EXPECT_TRUE(estimator.imu_preintegrator_arr.empty());
}

TEST(Odometry, StationaryGyroBiasSurvivesInitializationWithEmptyFeatures) {
    OdomEstimationClass estimator;
    std::string config = R2DIO_TEST_CONFIG;
    estimator.init(config);
    using Cloud = pcl::PointCloud<pcl::PointXYZRGBL>;
    estimator.initMapWithPoints(Cloud::Ptr(new Cloud), Cloud::Ptr(new Cloud));
    const Eigen::Vector3d bias(0.01, 0.02, -0.03);
    const Eigen::Vector3d gravity(0, 0, 9.81);
    for (int i = 0; i < 10; ++i) {
        estimator.addImuPreintegration({0.005, 0.005}, {gravity, gravity}, {bias, bias});
        if (!estimator.is_initialized)
            estimator.initialize();
    }
    ASSERT_TRUE(estimator.is_initialized);
    EXPECT_TRUE(estimator.pose_b_g_arr.back().isApprox(bias));
    EXPECT_LT(estimator.pose_r_arr.back().norm(), 1e-10);
    estimator.optimize();
    EXPECT_TRUE(estimator.pose_r_arr.back().allFinite());
    EXPECT_TRUE(estimator.pose_t_arr.back().allFinite());
}
}  // namespace

int main(int argc, char** argv) {
    testing::InitGoogleTest(&argc, argv);
    ros::Time::init();
    return RUN_ALL_TESTS();
}
