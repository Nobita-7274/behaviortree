/**
 * @file update.hpp
 * @brief 状态更新动作节点 - 持续将 ROS 2 数据刷入黑板
 *
 * 功能：
 * - 订阅裁判系统 Topic (hp, game_time, rfid_zx, rfid_bj, game_status)
 * - 解析补给区/控制区坐标参数
 * - 每次 tick 将最新数据写入黑板供其他节点读取
 * - 始终返回 RUNNING, 保持 Parallel 分支活跃
 *
 * BT.CPP V4 兼容 - 使用 StatefulActionNode
 */

#ifndef CUBOT_GUARD_BEHAVIOR_TREE__PLUGINS__ACTION__UPDATE_HPP_
#define CUBOT_GUARD_BEHAVIOR_TREE__PLUGINS__ACTION__UPDATE_HPP_

#include <string>
#include <memory>
#include <atomic>

#include "behaviortree_cpp/action_node.h"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float64.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/u_int8.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"

namespace cubot_guard_behavior_tree
{

/**
 * @brief Update - 状态更新节点, 持续将 ROS 2 数据刷入黑板
 *
 * 输入端口 (配置):
 *   - hp_topic: 血量 Topic (默认: /referee/hp, Float64)
 *   - time_topic: 比赛时间 Topic (默认: /referee/game_time, Float64)
 *   - rfid_zx_topic: RFID 增效区 Topic (默认: /referee/rfid_zx, Bool)
 *   - rfid_bj_topic: RFID 补给区 Topic (默认: /referee/rfid_bj, Bool)
 *   - game_status_topic: 比赛阶段 Topic (默认: /referee/game_status, UInt8)
 *   - supply_zone_pose_str: 补给区坐标 "x;y;z;qx;qy;qz;qw"
 *   - control_zone_pose_str: 控制区坐标 "x;y;z;qx;qy;qz;qw"
 *
 * 输出端口 (写入黑板):
 *   - hp: 当前血量 (0-400)
 *   - ltime: 比赛剩余时间 (0-500)
 *   - rfid_zx: RFID 增效区状态 (0/1)
 *   - rfid_bj: RFID 补给区状态 (0/1)
 *   - game_status: 比赛阶段 (0-5, UInt8)
 *   - supply_zone_center_pose: 补给区中心 PoseStamped
 *   - control_zone_center_pose: 控制区中心 PoseStamped
 *
 * 返回: 始终 RUNNING
 */
class Update : public BT::StatefulActionNode
{
public:
  Update(const std::string & name, const BT::NodeConfig & config);
  ~Update() override = default;

  static BT::PortsList providedPorts()
  {
    return {
      // 输入: ROS Topic 配置
      BT::InputPort<std::string>("hp_topic", "/referee/hp", "血量 Topic"),
      BT::InputPort<std::string>("time_topic", "/referee/game_time", "比赛时间 Topic"),
      BT::InputPort<std::string>("rfid_zx_topic", "/referee/rfid_zx", "RFID 增效区 Topic"),
      BT::InputPort<std::string>("rfid_bj_topic", "/referee/rfid_bj", "RFID 补给区 Topic"),
      BT::InputPort<std::string>("game_status_topic", "/referee/game_status", "比赛阶段 Topic"),
      BT::InputPort<std::string>(
        "supply_zone_pose_str", "-2.0;0.0;0.0;0.0;0.0;0.0;1.0",
        "补给区坐标 (x;y;z;qx;qy;qz;qw)"),
      BT::InputPort<std::string>(
        "control_zone_pose_str", "5.0;0.0;0.0;0.0;0.0;0.0;1.0",
        "控制区坐标 (x;y;z;qx;qy;qz;qw)"),

      // 输出: 写入黑板
      BT::OutputPort<double>("hp", "当前血量 (0-400)"),
      BT::OutputPort<double>("ltime", "比赛剩余时间 (0-500)"),
      BT::OutputPort<int>("rfid_zx", "RFID 增效区状态 (0/1)"),
      BT::OutputPort<int>("rfid_bj", "RFID 补给区状态 (0/1)"),
      BT::OutputPort<int>("game_status", "比赛阶段 (0-5, UInt8)"),
      BT::OutputPort<geometry_msgs::msg::PoseStamped>(
        "supply_zone_center_pose", "补给区中心坐标"),
      BT::OutputPort<geometry_msgs::msg::PoseStamped>(
        "control_zone_center_pose", "控制区中心坐标"),
    };
  }

  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

private:
  void initializeNode();

  /**
   * @brief 解析坐标字符串为 PoseStamped
   * @param str 格式: "x;y;z;qx;qy;qz;qw"
   * @return 解析后的 PoseStamped (frame_id = "map")
   */
  geometry_msgs::msg::PoseStamped parsePoseString(const std::string & str) const;

  /** @brief 将最新数据写入黑板 */
  void flushToBlackboard();

  // ROS 2 回调
  void hpCallback(const std_msgs::msg::Float64::SharedPtr msg);
  void timeCallback(const std_msgs::msg::Float64::SharedPtr msg);
  void rfidZxCallback(const std_msgs::msg::Bool::SharedPtr msg);
  void rfidBjCallback(const std_msgs::msg::Bool::SharedPtr msg);
  void gameStatusCallback(const std_msgs::msg::UInt8::SharedPtr msg);

  // ROS 2 节点与订阅者
  rclcpp::Node::SharedPtr node_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr hp_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr time_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr rfid_zx_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr rfid_bj_sub_;
  rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr game_status_sub_;

  // 缓存数据 (原子变量保证线程安全)
  std::atomic<double> hp_{100.0};
  std::atomic<double> ltime_{500.0};
  std::atomic<bool> rfid_zx_{false};
  std::atomic<bool> rfid_bj_{false};
  std::atomic<uint8_t> game_status_{0};

  // 静态坐标 (初始化后不变)
  geometry_msgs::msg::PoseStamped supply_zone_pose_;
  geometry_msgs::msg::PoseStamped control_zone_pose_;

  bool initialized_{false};
};

}  // namespace cubot_guard_behavior_tree

#endif  // CUBOT_GUARD_BEHAVIOR_TREE__PLUGINS__ACTION__UPDATE_HPP_
