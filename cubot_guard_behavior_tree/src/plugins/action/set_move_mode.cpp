/**
 * @file set_move_mode.cpp
 * @brief 设置底盘运动模式的同步动作节点实现
 *
 * 通过 /move_mode topic (std_msgs::msg::UInt8) 向串口节点发送运动模式指令.
 * QoS 使用 reliable + transient_local, 确保串口节点晚启动也能收到最后一条消息.
 */

#include "cubot_guard_behavior_tree/plugins/action/set_move_mode.hpp"

namespace cubot_guard_behavior_tree
{

SetMoveMode::SetMoveMode(
  const std::string & name,
  const BT::NodeConfig & config)
: BT::SyncActionNode(name, config),
  initialized_(false)
{
}

void SetMoveMode::initializePublisher()
{
  if (initialized_) {
    return;
  }

  // 获取 topic 名称
  std::string topic_name;
  if (!getInput("topic_name", topic_name)) {
    topic_name = "/move_mode";
  }

  // 创建 ROS 2 节点
  if (!node_) {
    node_ = rclcpp::Node::make_shared("set_move_mode_bt_node");
  }

  // 创建 publisher, transient_local 保证 latched 语义
  auto qos = rclcpp::QoS(1).reliable().transient_local();
  pub_ = node_->create_publisher<std_msgs::msg::UInt8>(topic_name, qos);

  RCLCPP_INFO(
    node_->get_logger(),
    "[SetMoveMode] 已创建 publisher: %s",
    topic_name.c_str());

  initialized_ = true;
}

BT::NodeStatus SetMoveMode::tick()
{
  initializePublisher();

  int mode = 0;
  if (!getInput("mode", mode)) {
    RCLCPP_ERROR(
      node_->get_logger(),
      "[SetMoveMode] 未能获取 mode 参数");
    return BT::NodeStatus::FAILURE;
  }

  std_msgs::msg::UInt8 msg;
  msg.data = static_cast<uint8_t>(mode);
  pub_->publish(msg);

  RCLCPP_INFO(
    node_->get_logger(),
    "[SetMoveMode] 已发布 move_mode=%d (%s)",
    mode, mode == 0 ? "小陀螺" : "正常");

  return BT::NodeStatus::SUCCESS;
}

}  // namespace cubot_guard_behavior_tree
