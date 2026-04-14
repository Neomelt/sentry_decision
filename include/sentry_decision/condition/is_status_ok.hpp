#ifndef RM_DECISION_IS_STATUS_OK_HPP_
#define RM_DECISION_IS_STATUS_OK_HPP_

#include "behaviortree_cpp/condition_node.h"
#include <rclcpp/rclcpp.hpp>

namespace rm_decision
{

/**
 * @brief 判断机器人状态是否健康
 *
 * 从黑板读取 current_hp 和 projectile_allowance_17mm，
 * 当血量 >= hp_min 且弹量 >= ammo_min 时返回 SUCCESS。
 */
class IsStatusOK : public BT::SimpleConditionNode
{
public:
  IsStatusOK(const std::string & name, const BT::NodeConfig & config);
  static BT::PortsList providedPorts();

private:
  BT::NodeStatus checkStatus();
  rclcpp::Logger logger_ = rclcpp::get_logger("IsStatusOK");
};

}  // namespace rm_decision

#endif  // RM_DECISION_IS_STATUS_OK_HPP_
