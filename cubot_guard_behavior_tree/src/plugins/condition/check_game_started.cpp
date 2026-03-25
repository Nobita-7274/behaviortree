/**
 * @file check_game_started.cpp
 * @brief 比赛开始检测条件节点实现
 *
 * 实现细节：
 * - 不订阅 ROS Topic, 直接从黑板读取 {game_status}
 * - {game_status} 由 Update 节点统一管理和刷新
 * - 简单相等比较: game_status == target_status -> SUCCESS (比赛已开始)
 */

#include "cubot_guard_behavior_tree/plugins/condition/check_game_started.hpp"

namespace cubot_guard_behavior_tree
{

CheckGameStarted::CheckGameStarted(const std::string & name, const BT::NodeConfig & config)
: BT::ConditionNode(name, config)
{
}

BT::NodeStatus CheckGameStarted::tick()
{
  // 从黑板读取当前比赛阶段
  int game_status = 0;
  if (!getInput("game_status", game_status)) {
    // 无法读取比赛阶段, 视为未开始
    return BT::NodeStatus::FAILURE;
  }

  // 255 表示无效/未初始化状态，视为未开始
  if (game_status == 255) {
    return BT::NodeStatus::FAILURE;
  }

  // 读取目标阶段
  int target_status = 4;
  getInput("target_status", target_status);

  // 判断比赛是否已开始
  if (game_status == target_status) {
    return BT::NodeStatus::SUCCESS;
  }

  return BT::NodeStatus::FAILURE;
}

}  // namespace cubot_guard_behavior_tree
