#include "sentry_decision/buff_mode_client.hpp"

namespace rm_decision
{

BuffModeClient::BuffModeClient(
  const std::string & name, const BT::NodeConfig & config,
  std::shared_ptr<rclcpp::Node> node)
: BT::StatefulActionNode(name, config), node_(node)
{
  client_ = rclcpp_action::create_client<BuffMode>(node_, "buff_mode");
  node_->get_parameter_or("require_buff_mode_server", require_server_, false);
}

BT::NodeStatus BuffModeClient::onStart()
{
  auto mode = getInput<int>("mode");
  if (!mode) {
    RCLCPP_ERROR(node_->get_logger(), "BuffModeClient: 无法读取 mode 端口");
    return BT::NodeStatus::FAILURE;
  }

  requested_mode_ = mode.value();

  if (requested_mode_ == applied_mode_) {
    return BT::NodeStatus::SUCCESS;
  }

  const auto wait_timeout = require_server_ ? std::chrono::seconds(2) : std::chrono::milliseconds(50);
  if (!client_->wait_for_action_server(wait_timeout)) {
    if (require_server_) {
      RCLCPP_WARN(node_->get_logger(), "BuffModeClient: buff_mode action server 未就绪");
      return BT::NodeStatus::FAILURE;
    }

    RCLCPP_WARN_THROTTLE(
      node_->get_logger(), *node_->get_clock(), 5000,
      "BuffModeClient: buff_mode action server 未就绪，当前以调试模式跳过增益切换");
    applied_mode_ = requested_mode_;
    return BT::NodeStatus::SUCCESS;
  }

  goal_done_ = false;
  goal_succeeded_ = false;
  goal_handle_.reset();

  BuffMode::Goal goal;
  goal.mode = static_cast<uint8_t>(requested_mode_);

  auto send_goal_options = rclcpp_action::Client<BuffMode>::SendGoalOptions();

  send_goal_options.goal_response_callback =
    [this](const GoalHandle::SharedPtr & goal_handle) {
      if (!goal_handle) {
        RCLCPP_WARN(node_->get_logger(), "BuffModeClient: 增益切换 Goal 被拒绝");
        goal_done_ = true;
        goal_succeeded_ = false;
        return;
      }

      goal_handle_ = goal_handle;
    };

  send_goal_options.feedback_callback =
    [this](GoalHandle::SharedPtr,
      const std::shared_ptr<const BuffMode::Feedback> feedback) {
      RCLCPP_DEBUG(
        node_->get_logger(), "BuffModeClient: 当前反馈模式 %u", feedback->current_mode);
    };

  send_goal_options.result_callback =
    [this](const GoalHandle::WrappedResult & result) {
      goal_done_ = true;
      if (result.code == rclcpp_action::ResultCode::SUCCEEDED &&
        result.result && result.result->success)
      {
        goal_succeeded_ = true;
        applied_mode_ = requested_mode_;
        RCLCPP_INFO(node_->get_logger(), "BuffModeClient: 增益模式切换成功 -> %d", requested_mode_);
        return;
      }

      goal_succeeded_ = false;
      RCLCPP_WARN(node_->get_logger(), "BuffModeClient: 增益模式切换失败，result code=%d",
        static_cast<int>(result.code));
    };

  client_->async_send_goal(goal, send_goal_options);
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus BuffModeClient::onRunning()
{
  rclcpp::spin_some(node_);

  if (goal_done_) {
    return goal_succeeded_ ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  }

  return BT::NodeStatus::RUNNING;
}

void BuffModeClient::onHalted()
{
  if (goal_handle_ && !goal_done_) {
    client_->async_cancel_goal(goal_handle_);
  }
}

BT::PortsList BuffModeClient::providedPorts()
{
  return {
    BT::InputPort<int>("mode", "目标增益模式: 1=ATTACK, 2=MOVE, 3=DEFENSE"),
  };
}

}  // namespace rm_decision
