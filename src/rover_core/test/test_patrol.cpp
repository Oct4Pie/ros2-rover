#include <behaviortree_cpp/bt_factory.h>
#include <gtest/gtest.h>

#include <chrono>
#include <thread>

using namespace std::chrono_literals;

TEST(PatrolDwell, CompletesAndRestartsAfterHalt) {
  BT::BehaviorTreeFactory factory;
  factory.registerFromPlugin(PATROL_LIB);
  auto tree = factory.createTreeFromText(
      R"(<root BTCPP_format="4"><BehaviorTree ID="Patrol">
          <PatrolDwell milliseconds="30"/>
        </BehaviorTree></root>)");
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  tree.haltTree();
  std::this_thread::sleep_for(35ms);
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  std::this_thread::sleep_for(35ms);
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::SUCCESS);
}
