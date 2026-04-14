#ifndef RM_DECISION_BUFF_MODE_CLIENT_HPP_
#define RM_DECISION_BUFF_MODE_CLIENT_HPP_

#include "behaviortree_cpp/action_node.h"
#include "behaviortree_cpp/bt_factory.h"
#include "rm_decision_cpp/action/buff_mode.hpp"
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

namespace rm_decision
{

class BuffModeClient : public BT::StatefulActionNode
{
public:
  using BuffMode = rm_decision_cpp::action::BuffMode;
  using GoalHandle = rclcpp_action::ClientGoalHandle<BuffMode>;

  BuffModeClient(const std::string & name, const BT::NodeConfig & config,
    std::shared_ptr<rclcpp::Node> node);
  ~BuffModeClient() override = default;

  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

  static BT::PortsList providedPorts();

private:
  rclcpp::Node::SharedPtr node_;
  rclcpp_action::Client<BuffMode>::SharedPtr client_;
  GoalHandle::SharedPtr goal_handle_;
  int requested_mode_ = 0;
  int applied_mode_ = -1;
  bool require_server_ = false;
  bool goal_done_ = false;
  bool goal_succeeded_ = false;
};

}  // namespace rm_decision

#endif  // RM_DECISION_BUFF_MODE_CLIENT_HPP_
