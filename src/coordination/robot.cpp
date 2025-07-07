/**
 * @file robot.cpp
 * @author Chao Cao (ccao1@andrew.cmu.edu)
 * @brief Class that maintains the information of a robot
 * @version 0.1
 * @date 2022-07-13
 *
 * @copyright Copyright (c) 2021
 *
 */

#include <coordination/robot.h>

namespace tare
{
  Robot::Robot(int id, tare::MobilityType mobility_type)
      : id_(id), secs_from_start_(0), in_comms_(true), lost_(false), finished_exploration_(true), visited_for_convoy_(false), mobility_type_(mobility_type)
  {
    position_.x = 0;
    position_.y = 0;
    position_.z = 0;

    in_comms_position_ = position_;
  }

  /**
   * @brief 判断指定类型的机器人是否能够在指定类型的地形上移动。
   * @param robot_type 机器人的移动类型
   * @param terrain_type 地形的移动类型
   * @return 如果机器人可以在该地形上移动，返回true；否则返回false。
   */
  bool Traversable(tare::MobilityType robot_type, tare::MobilityType terrain_type)
  {
    // 如果机器人的移动类型与地形类型相同，或者地形类型为"NONE"，则认为机器人可以在该地形上移动，返回true
    return robot_type == terrain_type || terrain_type == tare::MobilityType::NONE;
  }

  MobilityType StringToMobilityType(std::string type_name)
  {
    if (type_name == "wheeled")
    {
      return MobilityType::WHEELED;
    }
    else if (type_name == "tracked")
    {
      return MobilityType::TRACKED;
    }
    else if (type_name == "aerial")
    {
      return MobilityType::AERIAL;
    }
    else
    {
      ROS_INFO_STREAM("Invalid robot type: " << type_name << ", setting to wheeled by default");
      return MobilityType::WHEELED;
    }
  }

  std::string MobilityTypeToString(MobilityType type)
  {
    switch (type)
    {
    case MobilityType::WHEELED:
    {
      return "wheeled";
    }
    case MobilityType::TRACKED:
    {
      return "tracked";
    }
    case MobilityType::AERIAL:
    {
      return "aerial";
    }
    default:
    {
      ROS_ERROR_STREAM("Wrong robot type");
      return "wheeled";
    }
    }
  }

  VRPCost::VRPCost() : dropped_nodes_number_(INT_MAX), longest_route_length_(misc_utils_ns::INF_DISTANCE)
  {
  }

  VRPCost::VRPCost(int dropped_nodes_number, int longest_route_length)
      : dropped_nodes_number_(dropped_nodes_number), longest_route_length_(longest_route_length)
  {
  }

  std::ostream &operator<<(std::ostream &out, const VRPCost &cost)
  {
    out << "dropped: " << cost.dropped_nodes_number_ << " route: " << cost.longest_route_length_;
    return out;
  }

  /**
   * @brief 比较两个VRP成本的大小
   * @param cost1 第一个VRP成本
   * @param cost2 第二个VRP成本
   * @return 如果第一个成本小于第二个成本，则返回true；否则返回false。
   */
  bool LessCost(const VRPCost &cost1, const VRPCost &cost2)
  {
    // 比较丢弃节点数
    if (cost1.dropped_nodes_number_ < cost2.dropped_nodes_number_)
    {
      return true;
    }
    else if (cost1.dropped_nodes_number_ > cost2.dropped_nodes_number_)
    {
      return false;
    }
    else // 如果丢弃节点数相等，则比较最长路径长度
    {
      if (cost1.longest_route_length_ < cost2.longest_route_length_)
      {
        return true;
      }
      else
      {
        return false;
      }
    }
  }

  /**
   * @brief 解码全局VRP计划。
   * @param msg 包含VRP计划信息的向量
   * @param vrp_plan 存储解码后的VRP计划
   */
  void DecodeGlobalVRPPlan(const std::vector<int32_t> &msg, VRPPlan &vrp_plan)
  {
    int msg_length = msg.size();

    // 如果消息长度为0，表示无计划信息
    if (msg_length == 0)
    {
      // 设置VRP计划为无穷大的丢弃节点数和最大距离
      vrp_plan.cost_.dropped_nodes_number_ = INT_MAX;
      vrp_plan.cost_.longest_route_length_ = misc_utils_ns::INF_DISTANCE;
      vrp_plan.sampled_robots_ = 0;
      // 清空无通信、中继通信和假定通信的有序单元格ID列表
      vrp_plan.no_comms_ordered_cell_ids_.clear();
      vrp_plan.relay_comms_ordered_cell_ids_.clear();
      vrp_plan.assume_comms_ordered_cell_ids_.clear();
      return;
    }

    // 提取采样机器人数
    vrp_plan.sampled_robots_ = msg[0];

    // 清空无通信、中继通信和假定通信的有序单元格ID列表
    vrp_plan.no_comms_ordered_cell_ids_.clear();
    vrp_plan.relay_comms_ordered_cell_ids_.clear();
    vrp_plan.assume_comms_ordered_cell_ids_.clear();

    std::vector<int> no_comms_plan_msg;
    std::vector<int> relay_comms_plan_msg;
    std::vector<int> assume_comms_plan_msg;
    int break_count = 0;
    // 解析消息
    for (int i = 1; i < msg_length; i++)
    {
      if (msg[i] == -2) // 遇到分隔符"-2"表示下一个部分的开始
      {
        break_count++;
      }
      else
      {
        // 根据分隔符将消息解析到相应的列表中
        if (break_count == 0)
        {
          no_comms_plan_msg.push_back(msg[i]);
        }
        else if (break_count == 1)
        {
          relay_comms_plan_msg.push_back(msg[i]);
        }
        else if (break_count == 2)
        {
          assume_comms_plan_msg.push_back(msg[i]);
        }
        else
        {
          ROS_ERROR_STREAM("Error in decoding vrp plan: break count " << break_count);
        }
      }
    }

    // 解码无通信、中继通信和假定通信的有序单元格ID列表
    DecodeToOrderedCellIDs(no_comms_plan_msg, vrp_plan.no_comms_ordered_cell_ids_);
    DecodeToOrderedCellIDs(relay_comms_plan_msg, vrp_plan.relay_comms_ordered_cell_ids_);
    DecodeToOrderedCellIDs(assume_comms_plan_msg, vrp_plan.assume_comms_ordered_cell_ids_);
  }

  /**
   * @brief 解码消息到有序单元格ID列表。
   * @param msg 消息向量，包含单元格ID和分隔符(-1)
   * @param ordered_cell_ids 存储解码后的有序单元格ID列表
   */
  void DecodeToOrderedCellIDs(const std::vector<int> &msg, std::vector<std::vector<int>> &ordered_cell_ids)
  {
    ordered_cell_ids.clear(); // 清空存储有序单元格ID的向量
    std::vector<int> route;   // 用于存储单个路径的单元格ID序列
    for (int i = 0; i < msg.size(); i++)
    {
      if (msg[i] == -1) // 如果遇到分隔符
      {
        ordered_cell_ids.push_back(route); // 将当前路径加入有序单元格ID列表
        route.clear();                     // 清空当前路径
      }
      else
      {
        route.push_back(msg[i]); // 将单元格ID加入当前路径
      }
    }
  }

} // namespace tare