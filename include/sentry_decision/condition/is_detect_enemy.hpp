#ifndef RM_DECISION_IS_DETECT_ENEMY_HPP_
#define RM_DECISION_IS_DETECT_ENEMY_HPP_

#include "behaviortree_cpp/condition_node.h"
#include <rclcpp/rclcpp.hpp>
#include <vector>

namespace rm_decision
{

/**
 * @brief 判断视觉模块是否识别到敌方目标
 *
 * 从黑板读取 tracking（bool）和 armor_id（uint8），
 * 当 tracking 为 true 且 armor_id 在白名单中时返回 SUCCESS。
 * armor_id 列表用分号分隔，例如 "1;2;3;4;5;7"（联盟赛无工程，通常 1~5）。
 * 传入空列表表示不限制 armor_id，只要 tracking 为 true 即 SUCCESS。
 */
class IsDetectEnemy : public BT::SimpleConditionNode
{
public:
  IsDetectEnemy(const std::string & name, const BT::NodeConfig & config);
  static BT::PortsList providedPorts();

private:
  BT::NodeStatus checkEnemy();
  rclcpp::Logger logger_ = rclcpp::get_logger("IsDetectEnemy");
};

}  // namespace rm_decision

#endif  // RM_DECISION_IS_DETECT_ENEMY_HPP_
