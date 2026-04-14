#include "sentry_decision/condition/is_status_ok.hpp"
#include "behaviortree_cpp/bt_factory.h"

namespace rm_decision
{

IsStatusOK::IsStatusOK(const std::string & name, const BT::NodeConfig & config)
: BT::SimpleConditionNode(name, std::bind(&IsStatusOK::checkStatus, this), config)
{
}

BT::NodeStatus IsStatusOK::checkStatus()
{
  uint16_t current_hp = 0;
  uint16_t projectile_allowance = 0;
  int hp_min = 100;
  int ammo_min = 0;

  auto res_hp  = getInput("current_hp", current_hp);
  auto res_amm = getInput("projectile_allowance_17mm", projectile_allowance);
  getInput("hp_min", hp_min);
  getInput("ammo_min", ammo_min);

  if (!res_hp || !res_amm) {
    RCLCPP_DEBUG(logger_, "IsStatusOK: 黑板中无血量/弹量数据，返回 FAILURE");
    return BT::NodeStatus::FAILURE;
  }

  const bool hp_ok   = (current_hp >= static_cast<uint16_t>(hp_min));
  const bool ammo_ok = (projectile_allowance >= static_cast<uint16_t>(ammo_min));

  RCLCPP_DEBUG(
    logger_, "IsStatusOK: hp=%d(min %d) ammo=%d(min %d)",
    current_hp, hp_min, projectile_allowance, ammo_min);

  return (hp_ok && ammo_ok) ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

BT::PortsList IsStatusOK::providedPorts()
{
  return {
    BT::InputPort<uint16_t>("current_hp", "{current_hp}", "当前血量（黑板）"),
    BT::InputPort<uint16_t>("projectile_allowance_17mm", "{projectile_allowance_17mm}", "剩余弹量（黑板）"),
    BT::InputPort<int>("hp_min", 100, "最低血量阈值（联盟赛哨兵满血 400）"),
    BT::InputPort<int>("ammo_min", 10, "最低弹量阈值"),
  };
}

}  // namespace rm_decision
