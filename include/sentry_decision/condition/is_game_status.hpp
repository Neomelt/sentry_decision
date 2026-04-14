#ifndef RM_DECISION_IS_GAME_STATUS_HPP_
#define RM_DECISION_IS_GAME_STATUS_HPP_

#include "behaviortree_cpp/condition_node.h"
#include <rclcpp/rclcpp.hpp>

namespace rm_decision
{

/**
 * @brief 判断当前比赛状态是否符合预期
 *
 * 从黑板读取 game_progress 和 stage_remain_time，
 * 当比赛阶段和剩余时间均在设定范围内时返回 SUCCESS。
 */
class IsGameStatus : public BT::SimpleConditionNode
{
public:
  IsGameStatus(const std::string & name, const BT::NodeConfig & config);
  static BT::PortsList providedPorts();

private:
  BT::NodeStatus checkGameStatus();
  rclcpp::Logger logger_ = rclcpp::get_logger("IsGameStatus");
};

}  // namespace rm_decision

#endif  // RM_DECISION_IS_GAME_STATUS_HPP_
