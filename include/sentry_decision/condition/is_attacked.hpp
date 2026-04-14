#ifndef RM_DECISION_IS_ATTACKED_HPP_
#define RM_DECISION_IS_ATTACKED_HPP_

#include "behaviortree_cpp/condition_node.h"
#include <rclcpp/rclcpp.hpp>

namespace rm_decision
{

/**
 * @brief 判断机器人是否被装甲板攻击
 *
 * 从黑板读取 hurt_type（uint8）：
 *   1 = 装甲板被弹丸攻击
 * 被攻击时返回 SUCCESS，并根据 armor_id 输出建议的云台偏转方向 gimbal_yaw。
 */
class IsAttacked : public BT::SimpleConditionNode
{
public:
  IsAttacked(const std::string & name, const BT::NodeConfig & config);
  static BT::PortsList providedPorts();

private:
  BT::NodeStatus checkAttacked();
  rclcpp::Logger logger_ = rclcpp::get_logger("IsAttacked");
};

}  // namespace rm_decision

#endif  // RM_DECISION_IS_ATTACKED_HPP_
