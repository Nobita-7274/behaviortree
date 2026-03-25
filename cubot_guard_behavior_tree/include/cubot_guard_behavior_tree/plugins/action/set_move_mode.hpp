/**
 * @file set_move_mode.hpp
 * @brief 设置底盘运动模式的同步动作节点
 *
 * 通过 ROS 2 Topic 向串口节点发布 move_mode 指令,
 * 控制下位机底盘运动模式 (0=正常, 1=小陀螺).
 *
 * 战术用途:
 * - 驻守控制区时开启小陀螺旋转增强防御
 * - 撤退或导航时恢复正常模式
 *
 * BT.CPP V4 兼容
 */

#ifndef CUBOT_GUARD_BEHAVIOR_TREE__PLUGINS__ACTION__SET_MOVE_MODE_HPP_
#define CUBOT_GUARD_BEHAVIOR_TREE__PLUGINS__ACTION__SET_MOVE_MODE_HPP_

#include <string>

#include "behaviortree_cpp/action_node.h"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/u_int8.hpp"

namespace cubot_guard_behavior_tree
{

/**
 * @brief SetMoveMode - 发布底盘运动模式到 /move_mode topic
 *
 * 输入端口:
 *   - mode: 运动模式 (0=正常, 1=小陀螺)
 *   - topic_name: 发布的 topic 名称 (默认: /move_mode)
 *
 * 返回:
 *   - SUCCESS: 消息发布成功
 *   - FAILURE: 无法读取 mode 参数
 */
class SetMoveMode : public BT::SyncActionNode
{
public:
  SetMoveMode(const std::string & name, const BT::NodeConfig & config);

  ~SetMoveMode() override = default;

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<int>("mode", "运动模式: 0=小陀螺, 1=正常"),
      BT::InputPort<std::string>("topic_name", "/move_mode",
        "发布运动模式的 topic 名称"),
    };
  }

  BT::NodeStatus tick() override;

private:
  void initializePublisher();

  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr pub_;
  bool initialized_;
};

}  // namespace cubot_guard_behavior_tree

#endif  // CUBOT_GUARD_BEHAVIOR_TREE__PLUGINS__ACTION__SET_MOVE_MODE_HPP_
