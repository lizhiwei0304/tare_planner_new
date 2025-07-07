/**
 * @file rendezvous_manager.h
 * @author Chao Cao (ccao1@andrew.cmu.edu)
 * @brief Class that manages the rendezvous schedule
 * @version 0.1
 * @date 2022-07-30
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
#include <tare_msgs/ExplorationInfo.h>
#include <coordination/robot.h>

namespace tare
{
  class RendezvousManager
  {
  public:
    explicit RendezvousManager();   // 显式构造函数
    ~RendezvousManager() = default; // 默认析构函数

    // 获取当前会合单元ID
    int GetCurrentRendezvousCellID() { return curr_rendezvous_cell_id_; }

    // 获取下一个会合单元ID
    int GetNextRendezvousCellID() { return next_rendezvous_cell_id_; }

    // 设置当前会合单元ID
    void SetCurrentRendezvousCellID(int cell_id)
    {
      curr_rendezvous_cell_id_ = cell_id;
      initial_rendezvous_set_ = true;
    }

    // 设置下一个会合单元ID
    void SetNextRendezvousCellID(int cell_id)
    {
      next_rendezvous_cell_id_ = cell_id;
    }

    // 获取当前会合时间间隔
    int GetCurrentRendezvousTimeInterval()
    {
      return curr_rendezvous_time_interval_;
    }

    // 获取下一个会合时间间隔
    int GetNextRendezvousTimeInterval()
    {
      return next_rendezvous_time_interval_;
    }

    // 设置当前会合时间间隔
    void SetCurrentRendezvousTimeInterval(int time_interval)
    {
      curr_rendezvous_time_interval_ = time_interval;
    }

    // 设置下一个会合时间间隔
    void SetNextRendezvousTimeInterval(int time_interval)
    {
      next_rendezvous_time_interval_ = time_interval;
    }

    // 为下一次会合计划
    void PlanForNextRendezvous(const std::vector<tare::Robot> &robots, int self_id,
                               const std::vector<int> &global_exploring_cell_ids,
                               const std::vector<std::vector<std::vector<int>>> &distance_matrices,
                               int cell_to_cell_distance_offset);

    // 重置计划的下一次会合
    void ResetPlannedNextRendezvous()
    {
      planned_next_rendezvous_ = false;
    }

    // 同步下一次会合
    void SyncNextRendezvous(const std::vector<tare::Robot> &robots, int self_id);

    // 判断是否是会合时间
    bool TimeToMeet(int time_to_rendezvous);

    // 获取剩余会合时间
    int GetRemainingTimeToMeet();

    // 检查初始会合设置是否完成
    bool InitialRendezvousSet()
    {
      return initial_rendezvous_set_;
    }

    // 重置定时器
    void ResetTimer()
    {
      exploration_start_time_ = ros::Time::now();
    }

    // 更新当前会合计划
    void UpdateCurrentRendezvousPlan()
    {
      curr_rendezvous_cell_id_ = next_rendezvous_cell_id_;
      curr_rendezvous_time_interval_ = next_rendezvous_time_interval_;
    }

  private:
    int next_rendezvous_cell_id_;       // 下一个会合单元ID
    int next_rendezvous_time_interval_; // 下一个会合时间间隔

    int curr_rendezvous_cell_id_;       // 当前会合单元ID
    int curr_rendezvous_time_interval_; // 当前会合时间间隔

    int min_rendezvous_time_interval_; // 最小会合时间间隔
    int max_rendezvous_time_interval_; // 最大会合时间间隔

    ros::Time exploration_start_time_; // 探索开始时间
    bool initial_rendezvous_set_;      // 初始会合设置完成标志
    bool planned_next_rendezvous_;     // 计划的下一次会合标志
  };

} // namespace tare