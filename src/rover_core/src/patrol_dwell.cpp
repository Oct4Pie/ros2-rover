#include <behaviortree_cpp/action_node.h>
#include <behaviortree_cpp/bt_factory.h>

#include <chrono>

namespace rover {

class PatrolDwell : public BT::StatefulActionNode {
public:
  using BT::StatefulActionNode::StatefulActionNode;

  static BT::PortsList providedPorts() {
    return {BT::InputPort<unsigned>("milliseconds", 250U,
                                    "Stationary time at the waypoint")};
  }

  BT::NodeStatus onStart() override {
    const auto milliseconds = getInput<unsigned>("milliseconds");
    if (!milliseconds) {
      return BT::NodeStatus::FAILURE;
    }
    deadline_ = std::chrono::steady_clock::now() +
                std::chrono::milliseconds(*milliseconds);
    return onRunning();
  }

  BT::NodeStatus onRunning() override {
    return std::chrono::steady_clock::now() >= deadline_
               ? BT::NodeStatus::SUCCESS
               : BT::NodeStatus::RUNNING;
  }

  void onHalted() override { deadline_ = {}; }

private:
  std::chrono::steady_clock::time_point deadline_;
};

} // namespace rover

BT_REGISTER_NODES(factory) {
  factory.registerNodeType<rover::PatrolDwell>("PatrolDwell");
}
