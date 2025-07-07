/**
 * @file robot.h
 * @author Chao Cao (ccao1@andrew.cmu.edu)
 * @brief Class that maintains the information of a robot
 * @version 0.1
 * @date 2022-07-13
 *
 * @copyright Copyright (c) 2021
 *
 */

#pragma once

#include <memory>
#include <vector>

#include <ros/ros.h>
#include <std_msgs/Int32.h>
#include <geometry_msgs/PointStamped.h>

#include <utils/misc_utils.h>

namespace tare
{
  // 机器人的移动类型枚举
  enum class MobilityType
  {
    NONE = 0,    // 无移动类型
    WHEELED = 1, // 轮式移动
    TRACKED = 2, // 履带移动
    AERIAL = 3   // 空中移动
  };

  // 判断指定类型的机器人是否能够在指定类型的地形上移动
  bool Traversable(tare::MobilityType robot_type, tare::MobilityType terrain_type);

  // 将字符串转换为移动类型枚举
  MobilityType StringToMobilityType(std::string type_name);

  // 将移动类型枚举转换为字符串
  std::string MobilityTypeToString(MobilityType type);

  // VRP（Vehicle Routing Problem）成本结构体
  struct VRPCost
  {
    int dropped_nodes_number_;                                               // 丢弃节点数
    int longest_route_length_;                                               // 最长路径长度
    VRPCost();                                                               // 默认构造函数
    VRPCost(int dropped_nodes_number, int longest_route_length);             // 构造函数
    friend std::ostream &operator<<(std::ostream &out, const VRPCost &cost); // 输出流重载
  };

  // VRP（Vehicle Routing Problem）计划结构体
  struct VRPPlan
  {
    VRPCost cost_;                                                // VRP成本
    int32_t sampled_robots_;                                      // 采样机器人数
    std::vector<int> local_exploring_cell_ids_;                   // 本地探索单元格ID列表
    std::vector<std::vector<int>> no_comms_ordered_cell_ids_;     // 无通信顺序单元格ID列表
    std::vector<std::vector<int>> relay_comms_ordered_cell_ids_;  // 中继通信顺序单元格ID列表
    std::vector<std::vector<int>> assume_comms_ordered_cell_ids_; // 假定通信顺序单元格ID列表
  };

  // 解码全局VRP计划
  void DecodeGlobalVRPPlan(const std::vector<int32_t> &msg, VRPPlan &vrp_plan);

  // 解码到有序单元格ID列表
  void DecodeToOrderedCellIDs(const std::vector<int> &msg, std::vector<std::vector<int>> &ordered_cell_ids);

  // 比较VRP成本大小
  bool LessCost(const tare::VRPCost &cost1, const VRPCost &cost2);

  // 通信状态枚举
  enum class CommsStatus
  {
    IN_COMMS = 0,    // 在通信中
    RELAY_COMMS = 1, // 中继通信
    CONVOY = 2,      // 队列通信
    LOST_COMMS = 3   // 通信丢失
  };

  // 机器人结构体
  struct Robot
  {
    int id_;                                                  // 机器人ID
    uint32_t secs_from_start_;                                // 距离开始的秒数
    bool in_comms_;                                           // 是否在通信中
    bool lost_;                                               // 是否丢失
    bool finished_exploration_;                               // 是否完成探索
    bool visited_for_convoy_;                                 // 是否用于队列通信
    tare::MobilityType mobility_type_;                        // 移动类型
    geometry_msgs::Point position_;                           // 位置
    geometry_msgs::Point in_comms_position_;                  // 通信位置
    explicit Robot(int id, tare::MobilityType mobility_type); // 构造函数
    ~Robot() = default;                                       // 默认析构函数
    VRPPlan vrp_plan_;                                        // VRP计划
    int rendezvous_cell_id_;                                  // 会合单元格ID
  };
}