// Example "real" node, built as a plugin. It replaces the stub FollowPath
// because it is registered under the same ID with the same port.
// See SWAP.md. Copy this file as the starting point for your own nodes.
#include <behaviortree_cpp/bt_factory.h>

#include <iostream>

class RealFollowPath : public BT::StatefulActionNode
{
public:
  RealFollowPath(const std::string& name, const BT::NodeConfig& config)
    : BT::StatefulActionNode(name, config)
  {}

  // Same port as the stub: this is what keeps mission.xml working unchanged.
  static BT::PortsList providedPorts() { return {BT::InputPort<std::string>("path")}; }

  BT::NodeStatus onStart() override
  {
    auto path = getInput<std::string>("path");
    if(!path)
    {
      throw BT::RuntimeError("RealFollowPath: missing input [path]");
    }
    std::cout << "  [REAL FollowPath] sending '" << path.value() << "' to the controller\n";
    left_ = 3;  // a real node would send an action goal to your controller here
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus onRunning() override
  {
    // a real node would check the controller's result here
    return (--left_ <= 0) ? BT::NodeStatus::SUCCESS : BT::NodeStatus::RUNNING;
  }

  void onHalted() override
  {
    // a real node would cancel the controller goal here
    std::cout << "  [REAL FollowPath] cancelled, controller stops\n";
  }

private:
  int left_ = 0;
};

BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<RealFollowPath>("FollowPath");
}
