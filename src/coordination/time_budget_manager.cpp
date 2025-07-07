/*
 * @Author: lee lizw_0304@163.com
 * @Date: 2024-05-26 18:55:13
 * @LastEditors: lee lizw_0304@163.com
 * @LastEditTime: 2024-05-28 19:51:32
 * @FilePath: /src/tare_planner/src/coordination/time_budget_manager.cpp
 * @Description: 这是默认设置,请设置`customMade`, 打开koroFileHeader查看配置 进行设置: https://github.com/OBKoro1/koro1FileHeader/wiki/%E9%85%8D%E7%BD%AE
 */
/**
 * @file incremental_exploration_manager.cpp
 * @author Chao Cao (ccao1@andrew.cmu.edu)
 * @brief Class that manages the incremental exploration behavior
 * @version 0.1
 * @date 2022-08-07
 *
 * @copyright Copyright (c) 2021
 *
 */

#include <coordination/time_budget_manager.h>

namespace tare
{
  TimeBudgetManager::TimeBudgetManager()
  {
    exploration_start_time_ = ros::Time::now();
  }
} // namespace tare