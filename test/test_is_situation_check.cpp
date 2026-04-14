#include "gtest/gtest.h"

#include "sentry_decision/condition/is_situation_check.hpp"

namespace
{

BT::NodeConfig makeConfig(uint16_t my_base_hp, uint16_t my_outpost_hp)
{
  BT::NodeConfig config;
  config.blackboard = BT::Blackboard::create();
  config.blackboard->set("my_base_hp", my_base_hp);
  config.blackboard->set("my_outpost_hp", my_outpost_hp);
  config.input_ports["my_base_hp"] = "{my_base_hp}";
  config.input_ports["my_outpost_hp"] = "{my_outpost_hp}";
  config.input_ports["situation"] = "{situation}";
  config.input_ports["base_hp_threshold"] = "{base_hp_threshold}";
  return config;
}

}  // namespace

TEST(IsSituationCheckTest, FavorableWhenOutpostAlive)
{
  auto config = makeConfig(4000, 1000);
  config.blackboard->set("situation", std::string("favorable"));
  config.blackboard->set("base_hp_threshold", 2500);
  rm_decision::IsSituationCheck node("situation_check", config);
  EXPECT_EQ(node.executeTick(), BT::NodeStatus::SUCCESS);
}

TEST(IsSituationCheckTest, UnfavorableWhenOutpostLostAndBaseLow)
{
  auto config = makeConfig(2000, 0);
  config.blackboard->set("situation", std::string("unfavorable"));
  config.blackboard->set("base_hp_threshold", 2500);
  rm_decision::IsSituationCheck node("situation_check", config);
  EXPECT_EQ(node.executeTick(), BT::NodeStatus::SUCCESS);
}

TEST(IsSituationCheckTest, BalancedWhenOutpostLostButBaseHealthy)
{
  auto config = makeConfig(3000, 0);
  config.blackboard->set("situation", std::string("balanced"));
  config.blackboard->set("base_hp_threshold", 2500);
  rm_decision::IsSituationCheck node("situation_check", config);
  EXPECT_EQ(node.executeTick(), BT::NodeStatus::SUCCESS);
}

TEST(IsSituationCheckTest, FailureForMismatchedSituation)
{
  auto config = makeConfig(4000, 1000);
  config.blackboard->set("situation", std::string("unfavorable"));
  config.blackboard->set("base_hp_threshold", 2500);
  rm_decision::IsSituationCheck node("situation_check", config);
  EXPECT_EQ(node.executeTick(), BT::NodeStatus::FAILURE);
}
