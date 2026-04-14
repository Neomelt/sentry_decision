#include "sentry_decision/condition/is_detect_enemy.hpp"
#include "behaviortree_cpp/bt_factory.h"
#include <sstream>

namespace rm_decision
{

IsDetectEnemy::IsDetectEnemy(const std::string & name, const BT::NodeConfig & config)
: BT::SimpleConditionNode(name, std::bind(&IsDetectEnemy::checkEnemy, this), config)
{
}

BT::NodeStatus IsDetectEnemy::checkEnemy()
{
  bool tracking = false;
  uint8_t armor_id = 0;
  std::vector<int> expected_ids;

  auto res_track = getInput("tracking", tracking);
  auto res_id    = getInput("armor_id_bb", armor_id);
  getInput("armor_id", expected_ids);

  if (!res_track) {
    RCLCPP_DEBUG(logger_, "IsDetectEnemy: 黑板中无 tracking 数据");
    return BT::NodeStatus::FAILURE;
  }

  if (!tracking) {
    return BT::NodeStatus::FAILURE;
  }

  // 如果没有限制 armor_id，tracking=true 即可
  if (expected_ids.empty()) {
    return BT::NodeStatus::SUCCESS;
  }

  if (!res_id) {
    // 没有 armor_id 信息但 tracking 为 true，认为检测到
    return BT::NodeStatus::SUCCESS;
  }

  const bool id_match = std::find(expected_ids.begin(), expected_ids.end(),
    static_cast<int>(armor_id)) != expected_ids.end();

  return id_match ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

BT::PortsList IsDetectEnemy::providedPorts()
{
  return {
    BT::InputPort<bool>("tracking", "{tracking}", "自瞄是否正在追踪目标（黑板）"),
    BT::InputPort<uint8_t>("armor_id_bb", "{armor_id}", "当前追踪目标的装甲 ID（黑板）"),
    // armor_id 列表用分号分隔，例如 "1;2;3;4;5"（联盟赛无工程6号）
    BT::InputPort<std::vector<int>>("armor_id", "1;2;3;4;5;7",
      "允许的目标装甲ID列表，分号分隔，空=不限制"),
  };
}

}  // namespace rm_decision
