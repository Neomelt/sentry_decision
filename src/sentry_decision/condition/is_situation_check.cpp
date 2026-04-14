#include "sentry_decision/condition/is_situation_check.hpp"

namespace rm_decision
{

IsSituationCheck::IsSituationCheck(const std::string & name, const BT::NodeConfig & config)
: BT::SimpleConditionNode(name, [this](BT::TreeNode &) { return checkSituation(); }, config)
{
}

BT::NodeStatus IsSituationCheck::checkSituation()
{
  uint16_t my_base_hp = 0;
  uint16_t my_outpost_hp = 0;
  std::string situation = "balanced";
  int base_hp_threshold = 2500;

  const auto res_base = getInput("my_base_hp", my_base_hp);
  const auto res_outpost = getInput("my_outpost_hp", my_outpost_hp);
  getInput("situation", situation);
  getInput("base_hp_threshold", base_hp_threshold);

  if (!res_base || !res_outpost) {
    RCLCPP_DEBUG(logger_, "IsSituationCheck: 黑板中无基地/前哨血量数据");
    return BT::NodeStatus::FAILURE;
  }

  const bool favorable = my_outpost_hp > 0;
  const bool unfavorable = my_outpost_hp == 0 &&
    my_base_hp < static_cast<uint16_t>(base_hp_threshold);
  const bool balanced = !favorable && !unfavorable;

  if (situation == "favorable") {
    return favorable ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  }

  if (situation == "unfavorable") {
    return unfavorable ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  }

  if (situation == "balanced") {
    return balanced ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  }

  RCLCPP_WARN(logger_, "IsSituationCheck: 未知局面类型 '%s'", situation.c_str());
  return BT::NodeStatus::FAILURE;
}

BT::PortsList IsSituationCheck::providedPorts()
{
  return {
    BT::InputPort<uint16_t>("my_base_hp", "{my_base_hp}", "我方基地血量"),
    BT::InputPort<uint16_t>("my_outpost_hp", "{my_outpost_hp}", "我方前哨血量"),
    BT::InputPort<std::string>("situation", "balanced", "目标局面：favorable/unfavorable/balanced"),
    BT::InputPort<int>("base_hp_threshold", 2500, "不利局面的基地血量阈值"),
  };
}

}  // namespace rm_decision
