/**
 * @file rendezvous_manager.cpp
 * @author Chao Cao (ccao1@andrew.cmu.edu)
 * @brief Class that manages the rendezvous schedule
 * @version 0.1
 * @date 2022-07-31
 *
 * @copyright Copyright (c) 2021
 *
 */

#include <coordination/rendezvous_manager.h>

namespace tare
{
  RendezvousManager::RendezvousManager()
      : curr_rendezvous_cell_id_(-1), next_rendezvous_cell_id_(-1), curr_rendezvous_time_interval_(120), next_rendezvous_time_interval_(120), min_rendezvous_time_interval_(120), max_rendezvous_time_interval_(300), initial_rendezvous_set_(false), planned_next_rendezvous_(false)
  {
    exploration_start_time_ = ros::Time::now();
  }

  /**
   * 计划下一个会合点的路径
   * @param robots 所有机器人的信息向量
   * @param self_id 自身机器人的标识符
   * @param global_exploring_cell_ids 全局探索单元的 ID 向量
   * @param distance_matrices 机器人之间的距离矩阵向量
   * @param cell_to_cell_distance_offset 单元间距离的偏移量
   */
  void RendezvousManager::PlanForNextRendezvous(const std::vector<tare::Robot> &robots, int self_id, const std::vector<int> &global_exploring_cell_ids,
                                                const std::vector<std::vector<std::vector<int>>> &distance_matrices, int cell_to_cell_distance_offset)
  {
    // 记录探索开始时间
    exploration_start_time_ = ros::Time::now();

    // 标记是否从其他机器人处获取到会合点位置信息
    bool got_rendezvous_position_from_peer_robots = false;

    // 遍历所有机器人
    for (int i = 0; i < robots.size(); i++)
    {
      // 跳过自身机器人
      if (i == self_id)
      {
        continue;
      }

      // 临时修复：仅从机器人0处获取
      if (robots[i].in_comms_ && i == 0)
      {
        // 如果其他机器人的VRP计划中的通信有序单元ID不为空，并且数量大于等于2
        if (!robots[i].vrp_plan_.relay_comms_ordered_cell_ids_.empty() && robots[i].vrp_plan_.relay_comms_ordered_cell_ids_.front().size() >= 2)
        {
          // 获取下一个会合点的单元ID和时间间隔
          next_rendezvous_cell_id_ = robots[i].vrp_plan_.relay_comms_ordered_cell_ids_.front().front();
          next_rendezvous_time_interval_ = robots[i].vrp_plan_.relay_comms_ordered_cell_ids_.front()[1];
          // 标记从其他机器人处获取到会合点位置信息
          got_rendezvous_position_from_peer_robots = true;
          break;
        }
      }
    }

    // 如果获取到会合点位置信息或已经计划了下一个会合点，则返回
    if (got_rendezvous_position_from_peer_robots || planned_next_rendezvous_)
    {
      return;
    }

    // 如果全局探索单元ID数量为1，则选择该单元作为下一个会合点，并返回
    if (global_exploring_cell_ids.size() == 1)
    {
      next_rendezvous_cell_id_ = global_exploring_cell_ids[0];
      next_rendezvous_time_interval_ = min_rendezvous_time_interval_;
      return;
    }

    // 计算机器人数量
    int robot_num = distance_matrices.size();

    // 创建压缩矩阵
    std::vector<std::vector<int>> condense_matrix(global_exploring_cell_ids.size(),
                                                  std::vector<int>(global_exploring_cell_ids.size(), INT_MAX));

    // 填充压缩矩阵
    for (int i = 0; i < condense_matrix.size(); i++)
    {
      for (int j = 0; j < condense_matrix[i].size(); j++)
      {
        for (int robot_id = 0; robot_id < robot_num; robot_id++)
        {
          int dm_i = i + robot_num;
          int dm_j = j + robot_num;
          condense_matrix[i][j] = std::min(condense_matrix[i][j], distance_matrices[robot_id][dm_i][dm_j]);
        }
      }
    }

    // 计算最大长度向量
    std::vector<int> max_lengths(global_exploring_cell_ids.size(), INT_MIN);
    for (int i = 0; i < max_lengths.size(); i++)
    {
      int max_element_index = 0;
      max_lengths[i] = misc_utils_ns::GetMaxElement<int>(condense_matrix[i], max_element_index) - cell_to_cell_distance_offset;
    }

    // 计算最小长度和索引
    int min_length_index = 0;
    int min_length = misc_utils_ns::GetMinElement<int>(max_lengths, min_length_index);

    // 断言最小长度索引在合法范围内
    MY_ASSERT(min_length_index >= 0 && min_length_index < global_exploring_cell_ids.size());

    // 计算到最远单元的距离
    int distance_to_farthest_cell = max_lengths[min_length_index];

    // 断言到最远单元的距离小于无限远
    MY_ASSERT(distance_to_farthest_cell < misc_utils_ns::INF_DISTANCE);

    // 打印单元最大长度信息
    ROS_INFO_STREAM("cell max lengths: ");
    misc_utils_ns::PrintVector<int>(max_lengths);

    // 打印到最远单元的距离信息
    ROS_INFO_STREAM(misc_utils_ns::ColoredText("Distance to farthest cell: " + std::to_string(distance_to_farthest_cell),
                                               misc_utils_ns::TextColor::MAGENTA));

    // 计算下一个会合点的时间间隔
    next_rendezvous_time_interval_ = min_rendezvous_time_interval_ + distance_to_farthest_cell / 2;
    next_rendezvous_time_interval_ = std::min(next_rendezvous_time_interval_, max_rendezvous_time_interval_);

    // 设置下一个会合点的单元ID
    next_rendezvous_cell_id_ = global_exploring_cell_ids[min_length_index];

    // 标记已计划下一个会合点
    planned_next_rendezvous_ = true;
  }

  /**
   * 同步下一个会合点信息
   * @param robots 机器人向量，包含了所有机器人的信息
   * @param self_id 自身机器人的标识符
   */
  void RendezvousManager::SyncNextRendezvous(const std::vector<tare::Robot> &robots, int self_id)
  {
    // 遍历所有机器人
    for (int i = 0; i < robots.size(); i++)
    {
      // 跳过自身机器人
      if (i == self_id)
      {
        continue;
      }

      // 判断机器人是否在通信状态，并且其标识符小于自身标识符
      if (robots[i].in_comms_ && i < self_id)
      {
        // 判断机器人的VRP计划是否存在并且其中继通信有序的单元ID不为空，且单元ID数量大于等于2
        if (!robots[i].vrp_plan_.relay_comms_ordered_cell_ids_.empty() && robots[i].vrp_plan_.relay_comms_ordered_cell_ids_.front().size() >= 2)
        {
          // 将下一个会合点的单元ID和时间间隔设置为机器人的VRP计划中的第一个单元ID和时间间隔
          next_rendezvous_cell_id_ = robots[i].vrp_plan_.relay_comms_ordered_cell_ids_.front()[0];
          next_rendezvous_time_interval_ = robots[i].vrp_plan_.relay_comms_ordered_cell_ids_.front()[1];
          // 中断循环，因为已经找到下一个会合点信息
          break;
        }
      }
    }
  }

  /**
   * 检查是否到达会合时间
   * @param time_to_rendezvous 到会合点的时间
   * @return 如果剩余探索时间小于0，则返回true，否则返回false
   */
  bool RendezvousManager::TimeToMeet(int time_to_rendezvous)
  {
    // 计算剩余探索时间
    int remaining_exploration_time = curr_rendezvous_time_interval_ - (ros::Time::now() - exploration_start_time_).toSec();

    // 打印探索时间自启动以来的时间
    ROS_INFO_STREAM("exploration time since start: " << (ros::Time::now() - exploration_start_time_).toSec());

    // 打印剩余探索时间
    ROS_INFO_STREAM("remaining time: " << remaining_exploration_time);

    // 如果剩余探索时间小于0，则返回true，否则返回false
    if (remaining_exploration_time < 0)
    {
      return true;
    }
    else
    {
      return false;
    }
  }

  /**
   * 获取到达会合时间剩余的时间
   * @return 剩余探索时间（秒）
   */
  int RendezvousManager::GetRemainingTimeToMeet()
  {
    // 计算剩余探索时间
    int remaining_exploration_time = curr_rendezvous_time_interval_ - (ros::Time::now() - exploration_start_time_).toSec();
    return remaining_exploration_time;
  }

} // namespace tare