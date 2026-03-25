/**
 * @file register_nodes.cpp
 * @brief 统一的 BT 插件注册入口
 *
 * 所有自定义行为树节点在此统一注册。
 * BT_REGISTER_NODES 宏在整个共享库中只能出现一次，
 * 否则会产生多重定义链接错误。
 */

#include "behaviortree_cpp/bt_factory.h"

// 动作节点
#include "cubot_guard_behavior_tree/plugins/action/update.hpp"
#include "cubot_guard_behavior_tree/plugins/action/toggle_obstacle_avoidance.hpp"
#include "cubot_guard_behavior_tree/plugins/action/set_move_mode.hpp"
#include "cubot_guard_behavior_tree/plugins/action/generate_random_pose.hpp"

// 条件节点
#include "cubot_guard_behavior_tree/plugins/condition/check_hp.hpp"
#include "cubot_guard_behavior_tree/plugins/condition/check_game_started.hpp"
#include "cubot_guard_behavior_tree/plugins/condition/wait_rfid.hpp"

BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<cubot_guard_behavior_tree::Update>("Update");
  factory.registerNodeType<cubot_guard_behavior_tree::CheckHP>("CheckHP");
  factory.registerNodeType<cubot_guard_behavior_tree::CheckGameStarted>("CheckGameStarted");
  factory.registerNodeType<cubot_guard_behavior_tree::WaitRFID>("WaitRFID");
  factory.registerNodeType<cubot_guard_behavior_tree::ToggleObstacleAvoidance>(
    "ToggleObstacleAvoidance");
  factory.registerNodeType<cubot_guard_behavior_tree::SetMoveMode>(
    "SetMoveMode");
  factory.registerNodeType<cubot_guard_behavior_tree::GenerateRandomPose>(
    "GenerateRandomPose");
}
