/*
 * @Author: lizhiwei lizw_0304@163.com
 * @Date: 2024-03-13 09:17:00
 * @LastEditors: lee lizw_0304@163.com
 * @LastEditTime: 2024-05-28 19:51:05
 * @FilePath: /tare_planner/include/coordination/time_budget_manager.h
 * @Description: 这是默认设置,请设置`customMade`, 打开koroFileHeader查看配置 进行设置: https://github.com/OBKoro1/koro1FileHeader/wiki/%E9%85%8D%E7%BD%AE
 */
/**
 * @file incremental_exploration_manager.h
 * @author Chao Cao (ccao1@andrew.cmu.edu)
 * @brief Class that manages the incremental exploration behavior
 * @version 0.1
 * @date 2022-08-07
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
  class TimeBudgetManager
  {
  public:
    explicit TimeBudgetManager();   // 显式构造函数
    ~TimeBudgetManager() = default; // 默认析构函数

    // 获取时间预算
    int GetTimeBudget()
    {
      return time_budget_;
    }

    // 获取剩余探索时间
    int GetRemainingExplorationTime()
    {
      // 计算剩余探索时间
      int remaining_exploration_time = time_budget_ - (ros::Time::now() - exploration_start_time_).toSec();
      return remaining_exploration_time;
    }

    // 设置时间预算
    void SetTimeBudget(int time_budget)
    {
      time_budget_ = time_budget;
    }

    // 判断时间是否已用完
    bool TimesUp()
    {
      // 计算剩余探索时间
      int remaining_exploration_time = time_budget_ - (ros::Time::now() - exploration_start_time_).toSec();
      return remaining_exploration_time <= 0;
    }

  private:
    ros::Time exploration_start_time_; // 探索开始时间
    int time_budget_;                  // 时间预算
  };

} // namespace tare