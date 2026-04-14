#ifndef RM_DECISION_IS_SITUATION_CHECK_HPP_
#define RM_DECISION_IS_SITUATION_CHECK_HPP_

#include "behaviortree_cpp/condition_node.h"
#include <rclcpp/rclcpp.hpp>

namespace rm_decision
{

class IsSituationCheck : public BT::SimpleConditionNode
{
public:
  IsSituationCheck(const std::string & name, const BT::NodeConfig & config);
  static BT::PortsList providedPorts();

private:
  BT::NodeStatus checkSituation();
  rclcpp::Logger logger_ = rclcpp::get_logger("IsSituationCheck");
};

}  // namespace rm_decision

#endif  // RM_DECISION_IS_SITUATION_CHECK_HPP_
