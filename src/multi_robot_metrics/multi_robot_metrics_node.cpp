#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <nav_msgs/Odometry.h>
#include <std_msgs/Bool.h>
#include <std_msgs/Float32.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <tf/transform_datatypes.h>

#include <cmath>
#include <cstdint>
#include <ctime>
#include <fstream>
#include <iomanip>
#include <string>
#include <unordered_set>
#include <vector>

namespace
{
constexpr int kDefaultRobotCount = 3;
constexpr double kDefaultGridResolution = 0.5;
constexpr int kSystemDelay = 5;
constexpr double kTranslationThreshold = 0.05;
constexpr double kYawThreshold = 0.05;

struct GridKey
{
  std::int64_t x = 0;
  std::int64_t y = 0;

  bool operator==(const GridKey &other) const
  {
    return x == other.x && y == other.y;
  }
};

struct GridKeyHash
{
  std::size_t operator()(const GridKey &key) const
  {
    std::size_t seed = std::hash<std::int64_t>{}(key.x);
    const std::size_t hashed_y = std::hash<std::int64_t>{}(key.y);
    seed ^= hashed_y + 0x9e3779b97f4a7c15ULL + (seed << 6U) +
            (seed >> 2U);
    return seed;
  }
};

struct RobotInfo
{
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  double yaw = 0.0;
  double traveling_distance = 0.0;
  double runtime = 0.0;

  bool delay_initialized = false;
  int delay_count = 0;
  bool initialized = false;
  bool moved_recently = false;
  bool force_next_scan = false;

  std::unordered_set<GridKey, GridKeyHash> covered_cells;
};

std::vector<RobotInfo> robots;
std::unordered_set<GridKey, GridKeyHash> team_covered_cells;
ros::Time system_init_time;
bool exploration_started = false;
double grid_resolution = kDefaultGridResolution;
double grid_origin_x = 0.0;
double grid_origin_y = 0.0;
std::ofstream csv_file;

void LogMetrics(const ros::Time &time_now);

GridKey PositionToGrid(double x, double y)
{
  return GridKey{
      static_cast<std::int64_t>(
          std::floor((x - grid_origin_x) / grid_resolution)),
      static_cast<std::int64_t>(
          std::floor((y - grid_origin_y) / grid_resolution))};
}

double CoveredArea(const std::size_t cell_count)
{
  return static_cast<double>(cell_count) * grid_resolution * grid_resolution;
}

void RuntimeCallback(const std_msgs::Float32::ConstPtr &message, int id)
{
  robots.at(static_cast<std::size_t>(id)).runtime = message->data;
}

void StartCallback(const std_msgs::Bool::ConstPtr &message)
{
  if (!message || !message->data || exploration_started)
  {
    return;
  }

  for (RobotInfo &robot : robots)
  {
    robot.covered_cells.clear();
    robot.traveling_distance = 0.0;
    robot.runtime = 0.0;
    robot.moved_recently = false;
    robot.force_next_scan = true;
  }
  team_covered_cells.clear();

  system_init_time = ros::Time::now();
  exploration_started = true;
  LogMetrics(system_init_time);
  ROS_INFO_STREAM(
      "Exploration area measurement started at ROS time "
      << system_init_time.toSec());
}

void OdometryCallback(const nav_msgs::Odometry::ConstPtr &message, int id)
{
  RobotInfo &robot = robots.at(static_cast<std::size_t>(id));

  const double x = message->pose.pose.position.x;
  const double y = message->pose.pose.position.y;
  const double z = message->pose.pose.position.z;

  tf::Quaternion quaternion(message->pose.pose.orientation.x,
                            message->pose.pose.orientation.y,
                            message->pose.pose.orientation.z,
                            message->pose.pose.orientation.w);
  double roll = 0.0;
  double pitch = 0.0;
  double yaw = 0.0;
  tf::Matrix3x3(quaternion).getRPY(roll, pitch, yaw);

  const double dx = x - robot.x;
  const double dy = y - robot.y;
  const double dz = z - robot.z;
  double distance = std::sqrt(dx * dx + dy * dy + dz * dz);

  double yaw_difference = std::fabs(yaw - robot.yaw);
  if (yaw_difference > M_PI)
  {
    yaw_difference = 2.0 * M_PI - yaw_difference;
  }

  if (!robot.delay_initialized)
  {
    ++robot.delay_count;
    if (robot.delay_count > kSystemDelay)
    {
      robot.delay_initialized = true;
    }
    robot.x = x;
    robot.y = y;
    robot.z = z;
    robot.yaw = yaw;
    return;
  }

  if (!robot.initialized)
  {
    robot.initialized = true;
    distance = 0.0;
  }

  robot.moved_recently =
      distance > kTranslationThreshold || yaw_difference > kYawThreshold;

  if (robot.moved_recently)
  {
    robot.traveling_distance += distance;
    robot.x = x;
    robot.y = y;
    robot.z = z;
    robot.yaw = yaw;
  }
}

void CloudCallback(const sensor_msgs::PointCloud2ConstPtr &message, int id)
{
  RobotInfo &robot = robots.at(static_cast<std::size_t>(id));
  if (!exploration_started || !robot.delay_initialized || !robot.initialized ||
      (!robot.moved_recently && !robot.force_next_scan))
  {
    return;
  }

  robot.moved_recently = false;
  robot.force_next_scan = false;

  pcl::PointCloud<pcl::PointXYZI> input_cloud;
  pcl::fromROSMsg(*message, input_cloud);
  for (const pcl::PointXYZI &point : input_cloud.points)
  {
    if (std::isfinite(point.x) && std::isfinite(point.y))
    {
      const GridKey key = PositionToGrid(point.x, point.y);
      robot.covered_cells.insert(key);
      team_covered_cells.insert(key);
    }
  }

  LogMetrics(ros::Time::now());
}

void LogMetrics(const ros::Time &time_now)
{
  if (!exploration_started)
  {
    return;
  }

  double team_traveling_distance = 0.0;
  for (const RobotInfo &robot : robots)
  {
    team_traveling_distance += robot.traveling_distance;
  }

  const double elapsed_s = (time_now - system_init_time).toSec();

  csv_file << time_now.toSec() << ',' << elapsed_s << ','
           << CoveredArea(team_covered_cells.size());
  for (const RobotInfo &robot : robots)
  {
    csv_file << ',' << CoveredArea(robot.covered_cells.size());
  }
  csv_file << ',' << team_traveling_distance;
  for (const RobotInfo &robot : robots)
  {
    csv_file << ',' << robot.traveling_distance;
  }
  for (const RobotInfo &robot : robots)
  {
    csv_file << ',' << robot.runtime;
  }
  csv_file << '\n';
  csv_file.flush();

  if (!csv_file.good())
  {
    ROS_ERROR_THROTTLE(5.0, "Failed to write exploration area metrics CSV");
  }
}
}  // namespace

int main(int argc, char **argv)
{
  ros::init(argc, argv, "multi_robot_metrics");
  ros::NodeHandle node_handle;
  ros::NodeHandle private_node_handle("~");

  std::string output_dir;
  std::string start_topic;
  int robot_count = kDefaultRobotCount;
  private_node_handle.param<std::string>(
      "output_dir", output_dir, "/home/mrobots/mtare");
  private_node_handle.param<std::string>(
      "start_topic", start_topic, "/start_exploration");
  private_node_handle.param("robot_count", robot_count, kDefaultRobotCount);
  private_node_handle.param(
      "grid_resolution", grid_resolution, kDefaultGridResolution);
  private_node_handle.param("grid_origin_x", grid_origin_x, 0.0);
  private_node_handle.param("grid_origin_y", grid_origin_y, 0.0);

  if (robot_count < 1 || !std::isfinite(grid_resolution) ||
      grid_resolution <= 0.0)
  {
    ROS_FATAL("robot_count and grid_resolution must be positive");
    return 1;
  }
  robots.resize(static_cast<std::size_t>(robot_count));

  const time_t raw_time = time(nullptr);
  const tm *time_info = localtime(&raw_time);
  char time_string[64];
  strftime(time_string, sizeof(time_string), "%Y%m%d_%H%M%S", time_info);

  const std::string csv_path =
      output_dir + "/exploration_area_metrics_" + time_string + ".csv";
  csv_file.open(csv_path);
  if (!csv_file.is_open())
  {
    ROS_FATAL_STREAM("Failed to open metrics file: " << csv_path);
    return 1;
  }

  csv_file << "ros_time_s,ros_elapsed_s,team_covered_area_m2";
  for (int id = 0; id < robot_count; ++id)
  {
    csv_file << ",vehicle" << id << "_covered_area_m2";
  }
  csv_file << ",team_traveling_distance_m";
  for (int id = 0; id < robot_count; ++id)
  {
    csv_file << ",vehicle" << id << "_traveling_distance_m";
  }
  for (int id = 0; id < robot_count; ++id)
  {
    csv_file << ",vehicle" << id << "_runtime_s";
  }
  csv_file << '\n';
  csv_file.flush();
  if (!csv_file.good())
  {
    ROS_FATAL_STREAM("Failed to write metrics file header: " << csv_path);
    return 1;
  }
  csv_file << std::fixed << std::setprecision(6);

  ROS_INFO_STREAM(
      "Saving area metrics to " << csv_path
      << " with grid resolution " << grid_resolution << " m");

  std::vector<ros::Subscriber> cloud_subscribers;
  std::vector<ros::Subscriber> odometry_subscribers;
  std::vector<ros::Subscriber> runtime_subscribers;
  cloud_subscribers.reserve(static_cast<std::size_t>(robot_count));
  odometry_subscribers.reserve(static_cast<std::size_t>(robot_count));
  runtime_subscribers.reserve(static_cast<std::size_t>(robot_count));

  for (int id = 0; id < robot_count; ++id)
  {
    const std::string robot_namespace = "/vehicle" + std::to_string(id);
    cloud_subscribers.push_back(node_handle.subscribe<sensor_msgs::PointCloud2>(
        robot_namespace + "/registered_scan", 10,
        boost::bind(&CloudCallback, _1, id)));
    odometry_subscribers.push_back(node_handle.subscribe<nav_msgs::Odometry>(
        robot_namespace + "/state_estimation", 10,
        boost::bind(&OdometryCallback, _1, id)));
    runtime_subscribers.push_back(node_handle.subscribe<std_msgs::Float32>(
        robot_namespace + "/runtime", 10,
        boost::bind(&RuntimeCallback, _1, id)));
  }

  ros::Subscriber start_subscriber =
      node_handle.subscribe(start_topic, 2, StartCallback);

  ros::spin();
  csv_file.close();
  return 0;
}
