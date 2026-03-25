/**
 * @file update.cpp
 * @brief 状态更新动作节点实现
 *
 * 实现细节：
 * - 订阅 5 个 ROS 2 Topic (hp, game_time, rfid_zx, rfid_bj, game_status)
 * - 解析 2 个坐标字符串 (供给区, 控制区)
 * - 每次 tick 调用 spin_some 处理回调, 然后刷新黑板
 * - 始终返回 RUNNING, 保持 Parallel 分支活跃
 */

#include "cubot_guard_behavior_tree/plugins/action/update.hpp"

#include <sstream>

namespace cubot_guard_behavior_tree
{

Update::Update(const std::string & name, const BT::NodeConfig & config)
: BT::StatefulActionNode(name, config)
{
}

void Update::initializeNode()
{
  if (initialized_) {
    return;
  }

  // 创建 ROS 2 节点
  node_ = rclcpp::Node::make_shared("update_bt_node");

  // 获取 Topic 名称
  std::string hp_topic = "/referee/hp";
  std::string time_topic = "/referee/game_time";
  std::string rfid_zx_topic = "/referee/rfid_zx";
  std::string rfid_bj_topic = "/referee/rfid_bj";
  std::string game_status_topic = "/referee/game_status";
  getInput("hp_topic", hp_topic);
  getInput("time_topic", time_topic);
  getInput("rfid_zx_topic", rfid_zx_topic);
  getInput("rfid_bj_topic", rfid_bj_topic);
  getInput("game_status_topic", game_status_topic);

  // 创建订阅者
  hp_sub_ = node_->create_subscription<std_msgs::msg::Float64>(
    hp_topic,
    rclcpp::SensorDataQoS(),
    std::bind(&Update::hpCallback, this, std::placeholders::_1));

  time_sub_ = node_->create_subscription<std_msgs::msg::Float64>(
    time_topic,
    rclcpp::SensorDataQoS(),
    std::bind(&Update::timeCallback, this, std::placeholders::_1));

  rfid_zx_sub_ = node_->create_subscription<std_msgs::msg::Bool>(
    rfid_zx_topic,
    rclcpp::SensorDataQoS(),
    std::bind(&Update::rfidZxCallback, this, std::placeholders::_1));

  rfid_bj_sub_ = node_->create_subscription<std_msgs::msg::Bool>(
    rfid_bj_topic,
    rclcpp::SensorDataQoS(),
    std::bind(&Update::rfidBjCallback, this, std::placeholders::_1));

  game_status_sub_ = node_->create_subscription<std_msgs::msg::UInt8>(
    game_status_topic,
    rclcpp::SensorDataQoS(),
    std::bind(&Update::gameStatusCallback, this, std::placeholders::_1));

  // 解析静态坐标
  std::string supply_str = "-2.0;0.0;0.0;0.0;0.0;0.0;1.0";
  std::string control_str = "5.0;0.0;0.0;0.0;0.0;0.0;1.0";
  getInput("supply_zone_pose_str", supply_str);
  getInput("control_zone_pose_str", control_str);

  supply_zone_pose_ = parsePoseString(supply_str);
  control_zone_pose_ = parsePoseString(control_str);

  RCLCPP_INFO(
    node_->get_logger(),
    "[Update] 已初始化: hp=%s, time=%s, rfid_zx=%s, rfid_bj=%s, game_status=%s",
    hp_topic.c_str(), time_topic.c_str(),
    rfid_zx_topic.c_str(), rfid_bj_topic.c_str(), game_status_topic.c_str());
  RCLCPP_INFO(
    node_->get_logger(),
    "[Update] 补给区: (%.2f, %.2f), 控制区: (%.2f, %.2f)",
    supply_zone_pose_.pose.position.x, supply_zone_pose_.pose.position.y,
    control_zone_pose_.pose.position.x, control_zone_pose_.pose.position.y);

  initialized_ = true;
}

geometry_msgs::msg::PoseStamped Update::parsePoseString(const std::string & str) const
{
  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = "map";

  // 默认朝向
  pose.pose.orientation.w = 1.0;

  std::istringstream ss(str);
  char delim;
  ss >> pose.pose.position.x >> delim
     >> pose.pose.position.y >> delim
     >> pose.pose.position.z >> delim
     >> pose.pose.orientation.x >> delim
     >> pose.pose.orientation.y >> delim
     >> pose.pose.orientation.z >> delim
     >> pose.pose.orientation.w;

  return pose;
}

void Update::hpCallback(const std_msgs::msg::Float64::SharedPtr msg)
{
  hp_.store(msg->data);
}

void Update::timeCallback(const std_msgs::msg::Float64::SharedPtr msg)
{
  ltime_.store(msg->data);
}

void Update::rfidZxCallback(const std_msgs::msg::Bool::SharedPtr msg)
{
  rfid_zx_.store(msg->data);
}

void Update::rfidBjCallback(const std_msgs::msg::Bool::SharedPtr msg)
{
  rfid_bj_.store(msg->data);
}

void Update::gameStatusCallback(const std_msgs::msg::UInt8::SharedPtr msg)
{
  game_status_.store(msg->data);
  RCLCPP_DEBUG(node_->get_logger(),
    "[Update] 收到 game_status: %d", msg->data);
}

void Update::flushToBlackboard()
{
  int game_status = static_cast<int>(game_status_.load());
  setOutput("hp", hp_.load());
  setOutput("ltime", ltime_.load());
  setOutput("rfid_zx", rfid_zx_.load() ? 1 : 0);
  setOutput("rfid_bj", rfid_bj_.load() ? 1 : 0);
  setOutput("game_status", game_status);
  setOutput("supply_zone_center_pose", supply_zone_pose_);
  setOutput("control_zone_center_pose", control_zone_pose_);

  // 定期输出调试信息（每100次tick约10秒输出一次）
  static int flush_count = 0;
  if (++flush_count % 100 == 0) {
    RCLCPP_INFO(node_->get_logger(),
      "[Update] 黑板状态: hp=%.1f, game_status=%d, rfid_zx=%d, rfid_bj=%d",
      hp_.load(), game_status, rfid_zx_.load() ? 1 : 0, rfid_bj_.load() ? 1 : 0);
  }
}

BT::NodeStatus Update::onStart()
{
  initializeNode();
  flushToBlackboard();
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus Update::onRunning()
{
  // 处理 ROS 2 回调, 获取最新数据
  if (node_) {
    rclcpp::spin_some(node_);
  }

  // 刷新黑板
  flushToBlackboard();

  // 始终返回 RUNNING, 保持全天候更新
  return BT::NodeStatus::RUNNING;
}

void Update::onHalted()
{
  if (node_) {
    RCLCPP_WARN(
      node_->get_logger(),
      "[Update] 状态更新已停止");
  }
}

}  // namespace cubot_guard_behavior_tree


