/**
 * @file multi_robot_exploration_manager.cpp
 * @author Chao Cao (ccao1@andrew.cmu.edu)
 * @brief Class that maintains the exploration information from other robots
 * @version 0.1
 * @date 2021-12-26
 *
 * @copyright Copyright (c) 2021
 *
 */

#include <coordination/multi_robot_exploration_manager.h>
#include <utils/misc_utils.h>
#include <grid_world/grid_world.h>

namespace tare
{
  RobotManager::RobotManager(int id, MobilityType mobility_type)
      : robot_(id, mobility_type), exploration_info_updated_(false), position_updated_(false), info_update_time_(ros::Time::now()), exploration_info_count_(0)
  {
    name_ = tare::MobilityTypeToString(mobility_type) + std::to_string(id);
    in_range_robot_ids_ = (1 << id);
  }

  // 初始化回调函数
  void RobotManager::InitializeSubscribers(ros::NodeHandle &nh)
  {
    // 探索信息回调
    std::string exploration_info_topic = "/" + name_ + "/exploration_info";
    exploration_info_sub_ = nh.subscribe(exploration_info_topic, 1, &RobotManager::ExplorationInfoCallback, this);

    // 位置信息回调
    std::string position_topic = "/" + name_ + "/position";
    position_sub_ = nh.subscribe(position_topic, 1, &RobotManager::PositionCallback, this);

    // Debug
    std::cout << "Initialized robot " << name_ << std::endl;
    std::cout << "Subscribing to: " << std::endl;
    std::cout << exploration_info_topic << std::endl;
    std::cout << position_topic << std::endl;
  }

  /**
   * 完成对于 ExplorationInfo 的回调
   * 更新时间
   * 更新 robots_ids_
   * 更新 exploration_info_
   * 添加 local_exploring_cell_ids_
   * 添加 robot_update_secs_
   * 判断 finished_exploration_
   **/
  void RobotManager::ExplorationInfoCallback(const tare_msgs::ExplorationInfo::ConstPtr &exploration_info)
  {
    double update_from_last_sec = (ros::Time::now() - info_update_time_).toSec();
    info_update_time_ = ros::Time::now();

    // Just for sim
    if (!exploration_info->robot_update_secs.empty())
    {
      in_range_robot_ids_ = exploration_info->robot_update_secs.front();
    }

    if (!robot_.in_comms_)
    {
      return;
    }

    exploration_info_ = *exploration_info;

    std::vector<int32_t> msg;
    for (const auto &e : exploration_info_.global_cell_ids)
    {
      msg.push_back(e);
    }

    robot_.secs_from_start_ = exploration_info_.secs_from_start;

    tare::DecodeGlobalVRPPlan(msg, robot_.vrp_plan_);

    // std::cout << "*************************************" << std::endl;
    // std::cout << "robot " << robot_.id_
    //           << " no comms vrp plan size: " << robot_.vrp_plan_.no_comms_ordered_cell_ids_.size() << std::endl;

    robot_.vrp_plan_.local_exploring_cell_ids_.clear();
    for (const auto &e : exploration_info_.local_cell_ids)
    {
      robot_.vrp_plan_.local_exploring_cell_ids_.push_back(e);
    }

    robot_update_secs_.clear();
    if (!exploration_info_.robot_update_secs.empty())
    {
      for (int i = 1; i < exploration_info_.robot_update_secs.size(); i++)
      {
        robot_update_secs_.push_back(exploration_info_.robot_update_secs[i]);
      }
    }

    robot_positions_.clear();
    for (const auto &e : exploration_info_.robot_positions)
    {
      geometry_msgs::Point point;
      point.x = e.x;
      point.y = e.y;
      point.z = e.z;
      robot_positions_.push_back(point);
    }

    robot_.finished_exploration_ = false;
    if (robot_.vrp_plan_.local_exploring_cell_ids_.empty())
    {
      if (robot_.vrp_plan_.no_comms_ordered_cell_ids_.empty())
      {
        robot_.finished_exploration_ = true;
      }
      else if (robot_.vrp_plan_.no_comms_ordered_cell_ids_[robot_.id_].size() <= 2)
      {
        robot_.finished_exploration_ = true;
      }
    }

    robot_.visited_for_convoy_ = false;

    exploration_info_updated_ = true;
    exploration_info_count_++;
  }

  // 位置回调函数
  void RobotManager::PositionCallback(const geometry_msgs::PointStamped::ConstPtr &position)
  {
    // info_update_time_ = ros::Time::now();
    robot_.position_ = position->point;
    if (!robot_.in_comms_)
    {
      return;
    }
    robot_.in_comms_position_ = robot_.position_;
    position_updated_ = true;
  }

  // 返回 exploration_info_ 中的 cell
  void RobotManager::GetCells(std::vector<tare_msgs::Cell> &cells) const
  {
    cells.clear();
    for (const auto &cell : exploration_info_.cells)
    {
      cells.push_back(cell);
    }
  }

  // 返回 ExploringCellIDs
  void RobotManager::GetExploringCellIDs(std::vector<int> &exploring_cell_ids) const
  {
    exploring_cell_ids.clear();
    if (robot_.vrp_plan_.no_comms_ordered_cell_ids_.empty())
    {
      return;
    }
    for (int i = 0; i < robot_.vrp_plan_.no_comms_ordered_cell_ids_.size(); i++)
    {
      if (robot_.vrp_plan_.no_comms_ordered_cell_ids_[i].size() > 2)
      {
        for (int j = 1; j < robot_.vrp_plan_.no_comms_ordered_cell_ids_[i].size() - 1; j++)
        {
          exploring_cell_ids.push_back(robot_.vrp_plan_.no_comms_ordered_cell_ids_[i][j]);
        }
      }
    }
  }

  // 返回 RoadmapEdges
  void RobotManager::GetRoadmapEdges(std::vector<std::pair<int, int>> &roadmap_edges) const
  {
    roadmap_edges.clear();
    for (const auto &edge : exploration_info_.roadmap_edges)
    {
      roadmap_edges.emplace_back(edge.from_cell_id, edge.to_cell_id);
    }
  }

  // 返回 GetRoadmapEdges
  void RobotManager::GetRoadmapEdges(std::vector<tare_msgs::Edge> &roadmap_edges) const
  {
    roadmap_edges.clear();
    for (const auto &edge : exploration_info_.roadmap_edges)
    {
      roadmap_edges.push_back(edge);
    }
  }

  /*********************************************************************************************************************/

  MultiRobotExplorationManager::MultiRobotExplorationManager(ros::NodeHandle nh, ros::NodeHandle nh_private)
  {
    nh_private.getParam("robot_types", robot_types_);
    id_ = misc_utils_ns::getParam<int>(nh_private, "robot_id", 0);
    kRobotNum = misc_utils_ns::getParam<int>(nh_private, "kRobotNum", 1);
    kHeterogeneous = misc_utils_ns::getParam<bool>(nh_private, "kHeterogeneous", 1);
    kCommsRange = misc_utils_ns::getParam<double>(nh_private, "kCommsRange", DBL_MAX);
    kLostCommsSecThr = misc_utils_ns::getParam<int>(nh_private, "kLostCommsSecThr", 10);
    kTestID = misc_utils_ns::getParam<std::string>(nh_private, "kTestID", "0001");

    // 如果 不是异构系统 并且 robot_types_ 不为空，则将 robot_types_ 调整大小到 kRobotNum，并使用第一个元素填充
    if (!kHeterogeneous && !robot_types_.empty())
    {
      robot_types_.resize(kRobotNum, robot_types_.front());
    }

    // 输出调试信息，显示 kTestID 的值
    ROS_INFO_STREAM("multirobot manager: kTestID: " << kTestID);

    // 根据 kTestID 的第一个字符的值设置通信范围 kCommsRange
    if (kTestID[0] == '0')
    {
      // full comms
      kCommsRange = 1000.0;
    }
    else
    {
      // 如果 kTestID 的长度为 4，则将 kCommsRange 设置为 30.0
      if (kTestID.size() == 4)
      {
        kCommsRange = 30.0;
      }
      // 如果 kTestID 的长度为 6，则从 kTestID 中提取子串并将其转换为整数，然后赋给 kCommsRange
      else if (kTestID.size() == 6)
      {
        std::string comms_range_str = kTestID.substr(4, 2);
        kCommsRange = stoi(comms_range_str);
      }
      // 如果 kTestID 的长度为 7，则从 kTestID 中提取子串并将其转换为整数，然后赋给 kCommsRange
      else if (kTestID.size() == 7)
      {
        std::string comms_range_str = kTestID.substr(4, 3);
        kCommsRange = stoi(comms_range_str);
      }
      // 如果 kTestID 的长度不符合预期，则输出错误信息
      else
      {
        ROS_ERROR_STREAM("kTestID wrong size: " << kTestID.size());
      }
    }

    // 输出调试信息，显示 kRobotNum 和 kCommsRange 的值
    ROS_INFO_STREAM("multirobot manager: kRobotNum: " << kRobotNum);
    ROS_INFO_STREAM("multirobot manager: kCommsRange: " << kCommsRange);

    // 断言 id_ 的值在合理范围内，确保不会越界
    MY_ASSERT(id_ >= 0 && id_ < robot_types_.size());
    // 遍历 robot_types_ 数组，检查每个机器人类型是否合法，若不合法则输出错误信息并退出程序
    for (int i = 0; i < robot_types_.size(); i++)
    {
      std::string robot_type = robot_types_[i];
      if (tare::StringToMobilityType(robot_type) != MobilityType::NONE &&
          tare::StringToMobilityType(robot_type) != MobilityType::WHEELED &&
          tare::StringToMobilityType(robot_type) != MobilityType::TRACKED &&
          tare::StringToMobilityType(robot_type) != MobilityType::AERIAL)
      {
        ROS_ERROR_STREAM("Wrong robot type: " << robot_type);
        exit(1);
      }
    }

    // 根据 robot_types_ 中的机器人类型创建 RobotManager 对象，并根据当前机器人的 id 设置相关属性
    for (int i = 0; i < robot_types_.size(); i++)
    {
      robots_.push_back(RobotManager(i, tare::StringToMobilityType(robot_types_[i])));
      if (i == id_)
      {
        name_ = robot_types_[id_] + std::to_string(id_);
        type_ = tare::StringToMobilityType(robot_types_[i]);
        robots_[i].SetInComms(true);
      }
    }

    // 初始化其他机器人的订阅器
    for (int i = 0; i < robots_.size(); i++)
    {
      if (i == id_)
      {
        continue;
      }
      robots_[i].InitializeSubscribers(nh);
    }
  }

  void MultiRobotExplorationManager::GetRoadmapEdges(std::vector<tare_msgs::Edge> &roadmap_edges) const
  {
    // 清空路线图边缘向量
    roadmap_edges.clear();
    // 用于记录已添加的边缘的起始和终止单元格 ID 的向量
    std::vector<std::pair<int, int>> added_edges;

    // 遍历每个机器人
    for (const auto &robot : robots_)
    {
      // 获取当前机器人的路线图边缘信息，并存储在 robot_roadmap_edges 向量中
      std::vector<tare_msgs::Edge> robot_roadmap_edges;
      robot.GetRoadmapEdges(robot_roadmap_edges);

      // 遍历当前机器人的路线图边缘信息
      for (const auto &edge : robot_roadmap_edges)
      {
        // 获取当前边缘的起始和终止单元格 ID
        int from_cell_id = edge.from_cell_id;
        int to_cell_id = edge.to_cell_id;

        // 确保起始单元格 ID 小于等于终止单元格 ID
        if (from_cell_id > to_cell_id)
        {
          std::swap(from_cell_id, to_cell_id);
        }

        // 如果当前边缘未被添加过，则将其添加到路线图边缘向量中，并记录已添加的边缘
        if (std::find(added_edges.begin(), added_edges.end(), std::make_pair(from_cell_id, to_cell_id)) == added_edges.end())
        {
          roadmap_edges.push_back(edge);
          added_edges.emplace_back(from_cell_id, to_cell_id);
        }
      }
    }
  }

  void MultiRobotExplorationManager::UpdateCommsStatus(const geometry_msgs::Point &self_position)
  {
    // 重置当前机器人的邻近机器人列表
    robots_[id_].ResetInRangeRobotIDs();

    // 记录当前与当前机器人通信的机器人数量
    int in_comms_robot_count = 0;

    // 遍历所有机器人
    for (auto &robot : robots_)
    {
      // 如果当前机器人是自身，则跳过
      if (robot.GetID() == id_)
      {
        in_comms_robot_count++;
        continue;
      }

      // 计算当前机器人与上次更新信息时间之间的失联时间
      int lost_comms_sec = (ros::Time::now() - robot.GetInfoUpdateTime()).toSec();

      // 如果失联时间超过阈值，则将该机器人标记为失联状态
      if (lost_comms_sec > kLostCommsSecThr)
      {
        robot.SetInComms(false);
      }
      else
      {
        // 计算当前机器人与自身的距离
        double dist_to_self = misc_utils_ns::PointXYZDist<geometry_msgs::Point, geometry_msgs::Point>(robot.GetPosition(), self_position);

        // 如果距离在通信范围内，则将该机器人添加到当前机器人的邻近机器人列表中，并更新通信状态
        if (dist_to_self <= kCommsRange)
        {
          robots_[id_].SetRobotInRange(robot.GetID());
          if (robot.IsRobotInRange(id_))
          {
            robot.SetInComms(true);
            in_comms_robot_count++;
          }
        }
        else
        {
          // 否则将该机器人标记为失联状态
          robot.SetInComms(false);
        }
      }
    }

    // 不断迭代，直到当前与当前机器人通信的机器人数量不再变化
    int prev_in_comms_robot_count = 0;
    while (prev_in_comms_robot_count != in_comms_robot_count)
    {
      prev_in_comms_robot_count = in_comms_robot_count;
      in_comms_robot_count = 0;

      // 遍历所有机器人
      for (auto &robot : robots_)
      {
        // 如果当前机器人是自身，则跳过
        if (robot.GetID() == id_)
        {
          in_comms_robot_count++;
          continue;
        }

        // 如果当前机器人不处于通信状态，则跳过
        if (!robot.IsInComms())
        {
          continue;
        }

        // 记录当前机器人与当前机器人通信的机器人数量
        in_comms_robot_count++;

        // 遍历所有机器人
        for (auto &neighbor_robot : robots_)
        {
          // 如果邻近机器人是自身或者已经处于通信状态，则跳过
          if (neighbor_robot.GetID() == id_ || neighbor_robot.IsInComms())
          {
            continue;
          }

          // 计算当前机器人与邻近机器人的距离
          double dist_to_in_comms_robot = misc_utils_ns::PointXYZDist<geometry_msgs::Point, geometry_msgs::Point>(robot.GetPosition(), neighbor_robot.GetPosition());

          // 如果距离在通信范围内，则将邻近机器人添加到当前机器人的邻近机器人列表中，并更新通信状态
          if (dist_to_in_comms_robot <= kCommsRange)
          {
            robots_[id_].SetRobotInRange(neighbor_robot.GetID());
            if (neighbor_robot.IsRobotInRange(id_))
            {
              neighbor_robot.SetInComms(true);
              in_comms_robot_count++;
            }
          }
          else
          {
            // 否则将邻近机器人标记为失联状态
            neighbor_robot.SetInComms(false);
          }
        }
      }
    }
  }

  bool MultiRobotExplorationManager::IsInComms()
  {
    // 遍历所有机器人
    for (const auto &robot : robots_)
    {
      // 如果当前机器人是自身，则跳过
      if (robot.GetID() == id_)
      {
        continue;
      }

      // 如果当前机器人处于通信状态，并且其位置或探索信息已更新，则返回true
      if (robot.IsInComms() && (robot.PositionUpdated() || robot.ExplorationInfoUpdated()))
      {
        return true;
      }
    }

    // 如果没有发现与其他机器人通信且更新的机器人，则返回false
    return false;
  }

  void MultiRobotExplorationManager::UpdateGlobalKnowledge(const std::unique_ptr<grid_world_ns::GridWorld> &grid_world)
  {
    // 遍历所有机器人
    for (const auto &robot : robots_)
    {
      // 如果当前机器人的探索信息未更新或者是当前机器人本身，则跳过
      if (!robot.ExplorationInfoUpdated() || robot.GetID() == id_)
      {
        continue;
      }

      // 更新与当前机器人相关的单元格信息
      UpdateCells(robot, grid_world);

      // 更新与当前机器人相关的路线图信息
      UpdateRoadmap(robot, grid_world);
    }

    // 同步全局知识
    SyncGlobalKnowledge(grid_world);

    // 将其他机器人的探索信息更新状态设置为 false
    for (auto &robot : robots_)
    {
      if (robot.GetID() == id_)
      {
        continue;
      }
      robot.SetExplorationInfoUpdated(false);
    }
  }

  void MultiRobotExplorationManager::UpdateCells(const RobotManager &robot, const std::unique_ptr<grid_world_ns::GridWorld> &grid_world)
  {
    // 获取当前机器人的单元格信息
    std::vector<tare_msgs::Cell> cells;
    robot.GetCells(cells);

    // 遍历当前机器人的单元格信息
    for (const auto &cell : cells)
    {
      // 获取单元格 ID
      int cell_id = cell.id;

      // 如果单元格是网格世界的邻居，并且状态为探索中，则跳过
      if (grid_world->IsNeighbor(cell_id) && grid_world->GetCellStatus(cell_id) == grid_world_ns::CellStatus::EXPLORING)
      {
        continue;
      }

      // 将单元格信息转换为对应的枚举类型
      grid_world_ns::CellStatus cell_status = static_cast<grid_world_ns::CellStatus>(cell.status);
      tare::MobilityType mobility_type = static_cast<tare::MobilityType>(cell.mobility_type);
      int update_id = cell.update_id;

      // 获取单元格的上次更新 ID
      int prev_update_id = grid_world->GetCellUpdateID(cell_id);

      // 如果当前更新 ID 大于上次更新 ID，则更新单元格信息
      if (update_id > prev_update_id)
      {
        grid_world->SetCellUpdateID(cell_id, update_id);
        grid_world->ResetCellSyncCount(cell_id);
        grid_world->SetCellMobilityType(cell_id, mobility_type);

        // 获取单元格的上一个状态
        grid_world_ns::CellStatus prev_status = grid_world->GetCellStatus(cell_id);

        // 根据单元格的不同状态进行相应处理
        if ((prev_status == grid_world_ns::CellStatus::UNSEEN ||
             prev_status == grid_world_ns::CellStatus::COVERED_BY_OTHERS) &&
            cell_status == grid_world_ns::CellStatus::EXPLORING)
        {
          grid_world->SetCellStatus(cell_id, grid_world_ns::CellStatus::EXPLORING_BY_OTHERS);
          grid_world->ResetCellSync(cell_id);
        }
        else if ((prev_status == grid_world_ns::CellStatus::EXPLORING ||
                  prev_status == grid_world_ns::CellStatus::EXPLORING_BY_OTHERS ||
                  prev_status == grid_world_ns::CellStatus::UNSEEN) &&
                 cell_status == grid_world_ns::CellStatus::COVERED)
        {
          grid_world->SetCellStatus(cell_id, grid_world_ns::CellStatus::COVERED_BY_OTHERS);
          grid_world->ResetCellSync(cell_id);
        }
      }
    }

    // 获取当前机器人正在探索的单元格列表
    std::vector<int> robot_exploring_cell_ids;
    robot.GetExploringCellIDs(robot_exploring_cell_ids);

    // 遍历当前机器人正在探索的单元格列表
    for (const auto &cell_id : robot_exploring_cell_ids)
    {
      // 获取单元格状态
      grid_world_ns::CellStatus cell_status = grid_world->GetCellStatus(cell_id);

      // 如果单元格状态不是探索中或被其他机器人探索中，则重置单元格同步计数
      if (cell_status != grid_world_ns::CellStatus::EXPLORING &&
          cell_status != grid_world_ns::CellStatus::EXPLORING_BY_OTHERS)
      {
        grid_world->ResetCellSyncCount(cell_id);
      }
    }
  }

  void MultiRobotExplorationManager::UpdateRoadmap(const RobotManager &robot, const std::unique_ptr<grid_world_ns::GridWorld> &grid_world)
  {
    // 获取当前机器人的路线图边信息
    std::vector<tare_msgs::Edge> roadmap_edges;
    robot.GetRoadmapEdges(roadmap_edges);

    // 遍历当前机器人的路线图边信息
    for (const auto &edge : roadmap_edges)
    {
      // 获取边的起始单元格索引和目标单元格索引
      int from_cell_ind = edge.from_cell_id;
      int to_cell_ind = edge.to_cell_id;

      // 获取边的起始单元格类型和目标单元格类型
      tare::MobilityType from_cell_type = tare::MobilityType::NONE;
      tare::MobilityType to_cell_type = tare::MobilityType::NONE;
      grid_world_ns::GridWorld::DecodeRoadmapEdgeWeight(edge.weight, from_cell_type, to_cell_type);

      // 更新起始单元格和目标单元格的类型
      grid_world->SetCellMobilityType(from_cell_ind, from_cell_type);
      grid_world->SetCellMobilityType(to_cell_ind, to_cell_type);

      // 获取起始单元格和目标单元格的位置
      geometry_msgs::Point from_cell_position = grid_world->GetCellPosition(from_cell_ind);
      geometry_msgs::Point to_cell_position = grid_world->GetCellPosition(to_cell_ind);

      // 在网格世界中添加起始单元格和目标单元格的节点
      grid_world->AddRoadmapNode(from_cell_ind, from_cell_position, from_cell_type);
      grid_world->AddRoadmapNode(to_cell_ind, to_cell_position, to_cell_type);

      // 在网格世界中添加双向边
      grid_world->AddRoadmapTwoWayEdge(from_cell_ind, to_cell_ind);
    }
  }

  void MultiRobotExplorationManager::SyncGlobalKnowledge(const std::unique_ptr<grid_world_ns::GridWorld> &grid_world)
  {
    // 遍历所有机器人
    for (const auto &robot : robots_)
    {
      // 如果当前机器人的探索信息未更新或者是当前机器人本身，则跳过
      if (!robot.ExplorationInfoUpdated() || robot.GetID() == id_)
      {
        continue;
      }

      // 同步当前机器人的单元格信息
      SyncCells(robot, grid_world);
      // 同步当前机器人的探索中单元格信息
      // SyncExploringCells(robot, grid_world);
      // 同步当前机器人的已探索单元格信息
      // SyncExploredCells(robot, grid_world);
      // 同步当前机器人的路线图信息
      SyncRoadmap(robot, grid_world);
    }
  }

  void MultiRobotExplorationManager::SyncCells(const RobotManager &robot, const std::unique_ptr<grid_world_ns::GridWorld> &grid_world)
  {
    // 获取当前机器人的单元格信息
    std::vector<tare_msgs::Cell> cells;
    robot.GetCells(cells);

    // 遍历当前机器人的单元格信息
    for (const auto &cell : cells)
    {
      // 获取单元格 ID、已知的机器人 ID、更新 ID
      int cell_id = cell.id;
      int known_by_robot_ids = cell.known_by_robot_ids;
      int update_id = cell.update_id;

      // 获取单元格的上次更新 ID
      int prev_update_id = grid_world->GetCellUpdateID(cell_id);

      // 获取单元格的状态
      grid_world_ns::CellStatus cell_status = static_cast<grid_world_ns::CellStatus>(cell.status);

      // 如果当前更新 ID 大于等于上次更新 ID，则同步单元格信息
      if (update_id >= prev_update_id)
      {
        grid_world->SyncCellWithIDs(cell_id, known_by_robot_ids, cell_status);
      }
    }
  }

  void MultiRobotExplorationManager::SyncRoadmap(const RobotManager &robot, const std::unique_ptr<grid_world_ns::GridWorld> &grid_world)
  {
  }

  void MultiRobotExplorationManager::GetOutOfCommsRobotIndices(std::vector<int> &out_of_comms_robot_indices)
  {
    // 清空输出向量
    out_of_comms_robot_indices.clear();
    // 调整输出向量大小，初始化为 false
    out_of_comms_robot_indices.resize(robots_.size() + 1, false);
    // 确保当前机器人索引在合法范围内
    MY_ASSERT(id_ >= 0 && id_ < out_of_comms_robot_indices.size());
    // 将当前机器人标记为 true，表示它不在通信范围内
    out_of_comms_robot_indices[id_] = true;
    // 遍历所有机器人
    for (const auto &robot : robots_)
    {
      // 如果机器人在通信范围内，则标记为 true
      if (robot.IsInComms())
      {
        int robot_id = robot.GetID();
        // 确保机器人索引在合法范围内
        MY_ASSERT(robot_id >= 0 && robot_id < out_of_comms_robot_indices.size());
        out_of_comms_robot_indices[robot.GetID()] = true;
      }
    }
  }

  void MultiRobotExplorationManager::GetRobots(std::vector<Robot> &robots)
  {
    int robot_num = robots_.size();
    // 遍历每个机器人
    for (int i = 0; i < robot_num; i++)
    {
      if (i == id_)
      {
        continue;
      }
      // 对于每个机器人，找到其他机器人最近的通信位置
      for (int j = 0; j < robot_num; j++)
      {
        if (j == i)
        {
          continue;
        }
        // 如果某个机器人没有更新时间或位置信息，则跳过
        if (robots_[j].robot_update_secs_.empty() || robots_[j].robot_positions_.empty())
        {
          continue;
        }
        // 如果 j 机器人的更新时间晚于 i 机器人，则更新 i 机器人的通信位置和更新时间
        if (robots_[j].robot_update_secs_[i] > robots_[i].GetSecsFromStart())
        {
          robots_[i].SetInCommsPosition(robots_[j].robot_positions_[i]);
          robots_[i].SetSecsFromStart(robots_[j].robot_update_secs_[i]);
        }
      }
    }

    // 清除旧的机器人信息，将更新后的信息放入向量中
    robots.clear();
    for (const auto &robot_manager : robots_)
    {
      robots.push_back(robot_manager.GetRobot());
    }
  }

  void MultiRobotExplorationManager::UpdateRobotPosition(const geometry_msgs::Point &position)
  {
    // 更新当前机器人的位置信息和通信位置信息
    robots_[id_].SetPosition(position);
    robots_[id_].SetInCommsPosition(position);
  }

} // namespace tare