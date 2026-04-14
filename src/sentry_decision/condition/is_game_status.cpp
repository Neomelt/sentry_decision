#include "sentry_decision/condition/is_game_status.hpp"
#include "behaviortree_cpp/bt_factory.h"

namespace rm_decision
{

IsGameStatus::IsGameStatus(const std::string & name, const BT::NodeConfig & config)
: BT::SimpleConditionNode(name, std::bind(&IsGameStatus::checkGameStatus, this), config)
{
}

BT::NodeStatus IsGameStatus::checkGameStatus()
{
  uint8_t game_progress = 0;
  uint16_t stage_remain_time = 0;
  int expected_game_progress = 4;
  int min_remain_time = 0;
  int max_remain_time = 420;

  auto res_gp = getInput("game_progress", game_progress);
  auto res_rt = getInput("stage_remain_time", stage_remain_time);
  getInput("expected_game_progress", expected_game_progress);
  getInput("min_remain_time", min_remain_time);
  getInput("max_remain_time", max_remain_time);

  if (!res_gp || !res_rt) {
    RCLCPP_DEBUG(logger_, "IsGameStatus: 黑板中无 game_progress/stage_remain_time，返回 FAILURE");
    return BT::NodeStatus::FAILURE;
  }

  const bool progress_ok = (game_progress == static_cast<uint8_t>(expected_game_progress));
  const bool time_ok = (stage_remain_time >= min_remain_time) &&
                       (stage_remain_time <= max_remain_time);

  RCLCPP_DEBUG(
    logger_, "IsGameStatus: progress=%d(expect %d) remain=%ds [%d~%d]",
    game_progress, expected_game_progress, stage_remain_time, min_remain_time, max_remain_time);

  return (progress_ok && time_ok) ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

BT::PortsList IsGameStatus::providedPorts()
{
  return {
    BT::InputPort<uint8_t>("game_progress", "{game_progress}", "当前比赛阶段（黑板）"),
    BT::InputPort<uint16_t>("stage_remain_time", "{stage_remain_time}", "剩余时间（黑板）"),
    BT::InputPort<int>("expected_game_progress", 4, "预期比赛阶段（4=比赛中）"),
    BT::InputPort<int>("min_remain_time", 0, "最小剩余时间（秒）"),
    BT::InputPort<int>("max_remain_time", 420, "最大剩余时间（秒）"),
  };
}

}  // namespace rm_decision
