#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <nav_msgs/Odometry.h>
#include <std_msgs/Float32.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/filters/voxel_grid.h>
#include <tf/transform_datatypes.h>
#include <ctime>
#include <vector>
#include <fstream>
#include <string>

const int NUM_ROBOTS = 3;
const double VOXEL_SIZE = 0.5;
const int SYSTEM_DELAY = 5;
const double TRANS_THRESHOLD = 0.05;
const double YAW_THRESHOLD = 0.05;

struct RobotInfo
{
    double x = 0, y = 0, z = 0;
    double yaw = 0;
    double traveling_dis = 0;
    double explored_volume = 0;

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
    double dist = sqrt(dx * dx + dy * dy + dz * dz);

    double dyaw = fabs(yaw - robot.yaw);
    if (dyaw > M_PI)
        dyaw = 2 * M_PI - dyaw;

    // 延迟启动前几帧跳过
    if (!robot.delay_inited)
    {
        robot.delay_count++;
        if (robot.delay_count > SYSTEM_DELAY)
            robot.delay_inited = true;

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
        dist = 0.0;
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
        return;

    robot.moved_recently = false; // 只处理一次

    pcl::PointCloud<pcl::PointXYZI>::Ptr input_cloud(new pcl::PointCloud<pcl::PointXYZI>);
    pcl::fromROSMsg(*msg, *input_cloud);

    *robot.volume_cloud += *input_cloud;

    robot.voxel_filter.setInputCloud(robot.volume_cloud);
    robot.voxel_filter.filter(*robot.volume_cloud2);
    std::swap(robot.volume_cloud, robot.volume_cloud2);

    robot.explored_volume = VOXEL_SIZE * VOXEL_SIZE * VOXEL_SIZE * robot.volume_cloud->size();
}

void logCallback(const ros::TimerEvent &)
{
    pcl::PointCloud<pcl::PointXYZI>::Ptr merged(new pcl::PointCloud<pcl::PointXYZI>);
    for (const auto &robot : robots)
        *merged += *robot.volume_cloud;

    pcl::VoxelGrid<pcl::PointXYZI> global_filter;
    global_filter.setLeafSize(VOXEL_SIZE, VOXEL_SIZE, VOXEL_SIZE);
    global_filter.setInputCloud(merged);

    pcl::PointCloud<pcl::PointXYZI>::Ptr filtered(new pcl::PointCloud<pcl::PointXYZI>);
    global_filter.filter(*filtered);

    double total_volume = VOXEL_SIZE * VOXEL_SIZE * VOXEL_SIZE * filtered->size();
    double total_distance = 0.0;
    for (const auto &robot : robots)
        total_distance += robot.traveling_dis;

    double time_now = ros::Time::now().toSec();
    double time_duration = time_now - system_init_time;

    csv_file << total_volume << "," << total_distance << "," << runtime << "," << time_duration << "\n";
    ROS_INFO("[LOG] Volume: %.2f m3 (dedup), Distance: %.2f m, Runtime: %.1f s, TimeElapsed: %.1f s",
             total_volume, total_distance, runtime, time_duration);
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
    csv_file << "exploredVolume,travelingDis,runtime,timeDuration\n";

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
