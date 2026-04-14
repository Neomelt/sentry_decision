#include "sentry_decision/condition/is_attacked.hpp"
#include "behaviortree_cpp/bt_factory.h"
#include <cmath>

namespace rm_decision
{

IsAttacked::IsAttacked(const std::string & name, const BT::NodeConfig & config)
: BT::SimpleConditionNode(name, std::bind(&IsAttacked::checkAttacked, this), config)
{
}

BT::NodeStatus IsAttacked::checkAttacked()
{
  uint8_t hurt_type = 0;
  uint8_t armor_id  = 0;

  auto res = getInput("hurt_type", hurt_type);
  if (!res) {
    RCLCPP_DEBUG(logger_, "IsAttacked: 黑板中无 hurt_type 数据");
    return BT::NodeStatus::FAILURE;
  }

  // hurt_type == 1 表示装甲被弹丸攻击
  if (hurt_type != 1) {
    return BT::NodeStatus::FAILURE;
  }

  // 根据被打装甲 ID 推断敌方方向
  getInput("armor_id_bb", armor_id);
  float gimbal_yaw = 0.0f;
  switch (armor_id) {
    case 0: gimbal_yaw =  0.0f;          break;  // 前
    case 1: gimbal_yaw =  static_cast<float>(M_PI_2);  break;  // 左
    case 2: gimbal_yaw =  static_cast<float>(M_PI);    break;  // 后
    case 3: gimbal_yaw = -static_cast<float>(M_PI_2);  break;  // 右
    default: break;
  }

  setOutput("gimbal_pitch", 0.0f);
  setOutput("gimbal_yaw", gimbal_yaw);

  RCLCPP_DEBUG(logger_, "IsAttacked: 装甲 %d 被攻击，yaw=%.2f", armor_id, gimbal_yaw);
  return BT::NodeStatus::SUCCESS;
}

BT::PortsList IsAttacked::providedPorts()
{
  return {
    BT::InputPort<uint8_t>("hurt_type", "{hurt_type}",
      "受伤类型（1=装甲被弹丸攻击）（黑板）"),
    BT::InputPort<uint8_t>("armor_id_bb", "{armor_id}",
      "被攻击的装甲 ID（黑板）"),
    BT::OutputPort<float>("gimbal_pitch", "{gimbal_pitch}", "建议云台 pitch（固定 0）"),
    BT::OutputPort<float>("gimbal_yaw",   "{gimbal_yaw}",   "建议云台 yaw（朝向敌方）"),
  };
}

}  // namespace rm_decision
