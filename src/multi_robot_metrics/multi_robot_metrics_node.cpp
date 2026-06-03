#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <nav_msgs/Odometry.h>
#include <std_msgs/Float32.h>

#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/filters/voxel_grid.h>

#include <tf/transform_datatypes.h>
#include <boost/bind.hpp>

#include <ctime>
#include <cmath>
#include <vector>
#include <fstream>
#include <string>
#include <algorithm>
#include <iomanip>

const int NUM_ROBOTS = 3;
const double VOXEL_SIZE = 0.5;
const int SYSTEM_DELAY = 5;
const double TRANS_THRESHOLD = 0.05;
const double YAW_THRESHOLD = 0.05;
const double EPS = 1e-6;

struct RobotInfo
{
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
    double yaw = 0.0;
    double traveling_dis = 0.0;
    double explored_volume = 0.0;

    bool delay_inited = false;
    int delay_count = 0;

    bool initialized = false;
    double init_time = 0.0;

    bool moved_recently = false;

    pcl::PointCloud<pcl::PointXYZI>::Ptr volume_cloud;
    pcl::PointCloud<pcl::PointXYZI>::Ptr volume_cloud2;
    pcl::VoxelGrid<pcl::PointXYZI> voxel_filter;

    RobotInfo()
    {
        volume_cloud.reset(new pcl::PointCloud<pcl::PointXYZI>());
        volume_cloud2.reset(new pcl::PointCloud<pcl::PointXYZI>());
        voxel_filter.setLeafSize(VOXEL_SIZE, VOXEL_SIZE, VOXEL_SIZE);
    }
};

std::vector<RobotInfo> robots(NUM_ROBOTS);
double system_init_time = 0.0;
double runtime = 0.0;
std::ofstream csv_file;

double SafeDivide(double numerator, double denominator)
{
    if (std::fabs(denominator) < EPS)
    {
        return 0.0;
    }
    return numerator / denominator;
}

double ComputePathBalance(const std::vector<double> &distances)
{
    if (distances.empty())
    {
        return 0.0;
    }

    double min_dis = *std::min_element(distances.begin(), distances.end());
    double max_dis = *std::max_element(distances.begin(), distances.end());

    if (max_dis < EPS)
    {
        return 1.0;
    }

    return min_dis / max_dis;
}

void runtimeCallback(const std_msgs::Float32::ConstPtr &msg)
{
    runtime = msg->data;
}

void odometryCallback(const nav_msgs::Odometry::ConstPtr &msg, int id)
{
    auto &robot = robots[id];

    double time_now = msg->header.stamp.toSec();

    double x = msg->pose.pose.position.x;
    double y = msg->pose.pose.position.y;
    double z = msg->pose.pose.position.z;

    tf::Quaternion q(msg->pose.pose.orientation.x,
                     msg->pose.pose.orientation.y,
                     msg->pose.pose.orientation.z,
                     msg->pose.pose.orientation.w);
    double roll, pitch, yaw;
    tf::Matrix3x3(q).getRPY(roll, pitch, yaw);

    double dx = x - robot.x;
    double dy = y - robot.y;
    double dz = z - robot.z;
    double dist = std::sqrt(dx * dx + dy * dy + dz * dz);

    double dyaw = std::fabs(yaw - robot.yaw);
    if (dyaw > M_PI)
    {
        dyaw = 2.0 * M_PI - dyaw;
    }

    // 启动前跳过几帧，避免初始位姿跳变导致距离统计异常
    if (!robot.delay_inited)
    {
        robot.delay_count++;
        if (robot.delay_count > SYSTEM_DELAY)
        {
            robot.delay_inited = true;
        }

        robot.x = x;
        robot.y = y;
        robot.z = z;
        robot.yaw = yaw;
        return;
    }

    if (!robot.initialized)
    {
        robot.init_time = time_now;
        robot.initialized = true;
        robot.x = x;
        robot.y = y;
        robot.z = z;
        robot.yaw = yaw;
        return;
    }

    robot.moved_recently = (dist > TRANS_THRESHOLD || dyaw > YAW_THRESHOLD);

    if (robot.moved_recently)
    {
        robot.traveling_dis += dist;
        robot.x = x;
        robot.y = y;
        robot.z = z;
        robot.yaw = yaw;
    }
}

void cloudCallback(const sensor_msgs::PointCloud2ConstPtr &msg, int id)
{
    auto &robot = robots[id];

    if (!robot.delay_inited || !robot.initialized || !robot.moved_recently)
    {
        return;
    }

    // 每次检测到运动后，只处理一帧点云，降低重复累计
    robot.moved_recently = false;

    pcl::PointCloud<pcl::PointXYZI>::Ptr input_cloud(new pcl::PointCloud<pcl::PointXYZI>);
    pcl::fromROSMsg(*msg, *input_cloud);

    *robot.volume_cloud += *input_cloud;

    robot.voxel_filter.setInputCloud(robot.volume_cloud);
    robot.voxel_filter.filter(*robot.volume_cloud2);
    std::swap(robot.volume_cloud, robot.volume_cloud2);

    robot.explored_volume = VOXEL_SIZE * VOXEL_SIZE * VOXEL_SIZE * static_cast<double>(robot.volume_cloud->size());
}

void logCallback(const ros::TimerEvent &)
{
    std::vector<double> robot_volumes(NUM_ROBOTS, 0.0);
    std::vector<double> robot_distances(NUM_ROBOTS, 0.0);

    double sum_individual_volume = 0.0;
    double total_distance = 0.0;

    pcl::PointCloud<pcl::PointXYZI>::Ptr merged(new pcl::PointCloud<pcl::PointXYZI>);

    for (int i = 0; i < NUM_ROBOTS; ++i)
    {
        const auto &robot = robots[i];
        robot_volumes[i] = VOXEL_SIZE * VOXEL_SIZE * VOXEL_SIZE * static_cast<double>(robot.volume_cloud->size());
        robot_distances[i] = robot.traveling_dis;
        sum_individual_volume += robot_volumes[i];
        total_distance += robot_distances[i];
        *merged += *robot.volume_cloud;
    }

    // 对三台车合并后的点云再次做体素去重，得到全局不重复探索体积
    pcl::VoxelGrid<pcl::PointXYZI> global_filter;
    global_filter.setLeafSize(VOXEL_SIZE, VOXEL_SIZE, VOXEL_SIZE);
    global_filter.setInputCloud(merged);

    pcl::PointCloud<pcl::PointXYZI>::Ptr filtered(new pcl::PointCloud<pcl::PointXYZI>);
    global_filter.filter(*filtered);

    double total_volume = VOXEL_SIZE * VOXEL_SIZE * VOXEL_SIZE * static_cast<double>(filtered->size());

    double overlap_volume = sum_individual_volume - total_volume;
    if (overlap_volume < 0.0)
    {
        overlap_volume = 0.0;
    }

    double overlap_ratio = SafeDivide(overlap_volume, sum_individual_volume);
    double exploration_efficiency = SafeDivide(total_volume, total_distance);
    double volume_rate = SafeDivide(total_volume, runtime);
    double path_balance = ComputePathBalance(robot_distances);

    double time_now = ros::Time::now().toSec();
    double time_duration = time_now - system_init_time;

    csv_file << std::fixed << std::setprecision(6)
             << total_volume << ","
             << robot_volumes[0] << ","
             << robot_volumes[1] << ","
             << robot_volumes[2] << ","
             << total_distance << ","
             << robot_distances[0] << ","
             << robot_distances[1] << ","
             << robot_distances[2] << ","
             << overlap_volume << ","
             << overlap_ratio << ","
             << exploration_efficiency << ","
             << volume_rate << ","
             << path_balance << ","
             << runtime << ","
             << time_duration << "\n";
    csv_file.flush();

    ROS_INFO("[LOG] TotalVolume: %.2f m3, V0: %.2f, V1: %.2f, V2: %.2f, "
             "TotalDis: %.2f m, D0: %.2f, D1: %.2f, D2: %.2f, "
             "Overlap: %.2f m3, OverlapRatio: %.3f, Eff: %.3f m3/m, "
             "Rate: %.3f m3/s, Balance: %.3f, Runtime: %.1f s, TimeElapsed: %.1f s",
             total_volume, robot_volumes[0], robot_volumes[1], robot_volumes[2],
             total_distance, robot_distances[0], robot_distances[1], robot_distances[2],
             overlap_volume, overlap_ratio, exploration_efficiency, volume_rate,
             path_balance, runtime, time_duration);
}

int main(int argc, char **argv)
{
    ros::init(argc, argv, "multi_robot_metrics");
    ros::NodeHandle nh, pnh("~");

    std::string output_dir;
    pnh.param<std::string>("output_dir", output_dir, "/home/mrobots/cmu_ws");

    time_t raw_time = time(nullptr);
    tm *timeinfo = localtime(&raw_time);
    char time_str[64];
    strftime(time_str, sizeof(time_str), "%Y%m%d_%H%M%S", timeinfo);

    std::string csv_path = output_dir + "/exploration_metrics_" + std::string(time_str) + ".csv";
    csv_file.open(csv_path);
    if (!csv_file.is_open())
    {
        ROS_ERROR_STREAM("Failed to open CSV file: " << csv_path);
        return -1;
    }

    csv_file << "exploredVolume,"
             << "vehicle0Volume,vehicle1Volume,vehicle2Volume,"
             << "travelingDis,"
             << "vehicle0Dis,vehicle1Dis,vehicle2Dis,"
             << "overlapVolume,"
             << "overlapRatio,"
             << "explorationEfficiency,"
             << "volumeRate,"
             << "pathBalance,"
             << "runtime,"
             << "timeDuration\n";

    ROS_INFO_STREAM("Saving metrics to: " << csv_path);

    // system_init_time = ros::Time::now().toSec();

    // 等待ros::Time正常
    if (ros::Time::isSimTime()) {
        ROS_INFO("Using simulation time.");
    }
    while (ros::Time::now().toSec() == 0) {
        ROS_WARN_THROTTLE(1, "Waiting for ROS time...");
        ros::Duration(0.1).sleep();
    }

    system_init_time = ros::Time::now().toSec();
    ROS_INFO_STREAM("System init time: " << system_init_time);

    std::vector<ros::Subscriber> cloud_subs;
    std::vector<ros::Subscriber> odom_subs;

    for (int i = 0; i < NUM_ROBOTS; ++i)
    {
        std::string ns = "/vehicle" + std::to_string(i);
        std::string cloud_topic = ns + "/registered_scan";
        std::string odom_topic = ns + "/state_estimation";

        cloud_subs.push_back(
            nh.subscribe<sensor_msgs::PointCloud2>(
                cloud_topic, 10, boost::bind(&cloudCallback, _1, i)));

        odom_subs.push_back(
            nh.subscribe<nav_msgs::Odometry>(
                odom_topic, 10, boost::bind(&odometryCallback, _1, i)));
    }

    ros::Subscriber runtime_sub = nh.subscribe("/vehicle2/runtime", 10, runtimeCallback);
    ros::Timer log_timer = nh.createTimer(ros::Duration(1.0), logCallback);

    ros::spin();
    csv_file.close();
    return 0;
}
