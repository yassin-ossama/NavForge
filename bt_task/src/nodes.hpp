// The node library used in mission.xml. Members do NOT need to read this file.
#pragma once
#include <behaviortree_cpp/bt_factory.h>

#include "world.hpp"

constexpr double kBatteryLow = 20.0;  // BatteryOK fails at or below this level
constexpr int kLegTicks = 4;          // ticks needed to drive one leg
constexpr int kRelocaliseTicks = 3;
constexpr int kWaitTicks = 3;
constexpr int kReturnTicks = 3;

// ---------------------------------------------------------------- Conditions

class BatteryOK : public BT::ConditionNode
{
public:
  BatteryOK(const std::string& name, const BT::NodeConfig& config, WorldPtr w)
    : BT::ConditionNode(name, config), w_(w)
  {}
  static BT::PortsList providedPorts() { return {}; }
  BT::NodeStatus tick() override
  {
    bool ok = w_->battery > kBatteryLow;
    if(!ok && !warned_)
    {
      warned_ = true;
      char buf[64];
      std::snprintf(buf, sizeof(buf), "BatteryOK: battery low (%.0f%%)", w_->battery);
      w_->log("battery_low", buf);
    }
    return ok ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  }

private:
  WorldPtr w_;
  bool warned_ = false;
};

class IsLocalised : public BT::ConditionNode
{
public:
  IsLocalised(const std::string& name, const BT::NodeConfig& config, WorldPtr w)
    : BT::ConditionNode(name, config), w_(w)
  {}
  static BT::PortsList providedPorts() { return {}; }
  BT::NodeStatus tick() override
  {
    return w_->localised ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  }

private:
  WorldPtr w_;
};

// ------------------------------------------------------------------- Actions

// Takes a few ticks, then the rover is localised.
class Relocalise : public BT::StatefulActionNode
{
public:
  Relocalise(const std::string& name, const BT::NodeConfig& config, WorldPtr w)
    : BT::StatefulActionNode(name, config), w_(w)
  {}
  static BT::PortsList providedPorts() { return {}; }
  BT::NodeStatus onStart() override
  {
    left_ = kRelocaliseTicks;
    w_->log("relocalise_start", "Relocalise: started");
    return BT::NodeStatus::RUNNING;
  }
  BT::NodeStatus onRunning() override
  {
    if(--left_ <= 0)
    {
      w_->localised = true;
      w_->log("relocalise_done", "Relocalise: done, rover is localised");
      return BT::NodeStatus::SUCCESS;
    }
    return BT::NodeStatus::RUNNING;
  }
  void onHalted() override { w_->log("relocalise_halted", "Relocalise: HALTED"); }

private:
  WorldPtr w_;
  int left_ = 0;
};

// Instant. FAILS when no path to the goal can be found.
class ComputePath : public BT::SyncActionNode
{
public:
  ComputePath(const std::string& name, const BT::NodeConfig& config, WorldPtr w)
    : BT::SyncActionNode(name, config), w_(w)
  {}
  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<std::string>("goal"), BT::OutputPort<std::string>("path")};
  }
  BT::NodeStatus tick() override
  {
    auto goal = getInput<std::string>("goal");
    if(!goal)
    {
      throw BT::RuntimeError("ComputePath: missing required input [goal]: ", goal.error());
    }
    w_->goal = goal.value();
    if(w_->isBlocked(goal.value()))
    {
      w_->log("compute_fail", "ComputePath " + goal.value() + ": NO PATH FOUND");
      return BT::NodeStatus::FAILURE;
    }
    setOutput("path", "path_to_" + goal.value());
    w_->log("compute_ok", "ComputePath " + goal.value() + ": path found");
    return BT::NodeStatus::SUCCESS;
  }

private:
  WorldPtr w_;
};

// Drives to the goal. Takes several ticks and drains the battery.
class FollowPath : public BT::StatefulActionNode
{
public:
  FollowPath(const std::string& name, const BT::NodeConfig& config, WorldPtr w)
    : BT::StatefulActionNode(name, config), w_(w)
  {}
  static BT::PortsList providedPorts() { return {BT::InputPort<std::string>("path")}; }
  BT::NodeStatus onStart() override
  {
    auto path = getInput<std::string>("path");
    const std::string prefix = "path_to_";
    if(!path || path.value().rfind(prefix, 0) != 0)
    {
      throw BT::RuntimeError("FollowPath: input [path] holds no path. Did ComputePath write "
                             "it to the same {path} entry before FollowPath ran?");
    }
    goal_ = path.value().substr(prefix.size());
    left_ = kLegTicks;
    w_->log("follow_start", "FollowPath " + goal_ + ": driving...");
    return BT::NodeStatus::RUNNING;
  }
  BT::NodeStatus onRunning() override
  {
    w_->battery -= w_->sc.drain;
    if(w_->battery < 0)
    {
      w_->battery = 0;
    }
    if(--left_ <= 0)
    {
      w_->visited.push_back(goal_);
      char buf[96];
      std::snprintf(buf, sizeof(buf), "FollowPath %s: ARRIVED (battery %.0f%%)", goal_.c_str(),
                    w_->battery);
      w_->log("follow_done", buf);
      return BT::NodeStatus::SUCCESS;
    }
    return BT::NodeStatus::RUNNING;
  }
  void onHalted() override { w_->log("follow_halted", "FollowPath " + goal_ + ": HALTED, rover stops"); }

private:
  WorldPtr w_;
  std::string goal_;
  int left_ = 0;
};

// Waits a few ticks. Each completed wait helps a blocked path clear.
class Wait : public BT::StatefulActionNode
{
public:
  Wait(const std::string& name, const BT::NodeConfig& config, WorldPtr w)
    : BT::StatefulActionNode(name, config), w_(w)
  {}
  static BT::PortsList providedPorts() { return {}; }
  BT::NodeStatus onStart() override
  {
    left_ = kWaitTicks;
    w_->log("wait_start", "Wait: waiting...");
    return BT::NodeStatus::RUNNING;
  }
  BT::NodeStatus onRunning() override
  {
    if(--left_ <= 0)
    {
      w_->waits[w_->goal]++;
      w_->log("wait_done", "Wait: done");
      return BT::NodeStatus::SUCCESS;
    }
    return BT::NodeStatus::RUNNING;
  }
  void onHalted() override { w_->log("wait_halted", "Wait: HALTED"); }

private:
  WorldPtr w_;
  int left_ = 0;
};

class ReturnToBase : public BT::StatefulActionNode
{
public:
  ReturnToBase(const std::string& name, const BT::NodeConfig& config, WorldPtr w)
    : BT::StatefulActionNode(name, config), w_(w)
  {}
  static BT::PortsList providedPorts() { return {}; }
  BT::NodeStatus onStart() override
  {
    left_ = kReturnTicks;
    w_->log("return_start", "ReturnToBase: heading home...");
    return BT::NodeStatus::RUNNING;
  }
  BT::NodeStatus onRunning() override
  {
    if(--left_ <= 0)
    {
      w_->at_base = true;
      w_->log("return_done", "ReturnToBase: rover is at base");
      return BT::NodeStatus::SUCCESS;
    }
    return BT::NodeStatus::RUNNING;
  }
  void onHalted() override { w_->log("return_halted", "ReturnToBase: HALTED"); }

private:
  WorldPtr w_;
  int left_ = 0;
};

// Registers the stub nodes. An ID that is already registered (for example by a
// plugin with your real node) is left alone, so real nodes override the stubs.
inline void registerNodes(BT::BehaviorTreeFactory& f, WorldPtr w)
{
  auto missing = [&f](const char* id) { return f.manifests().count(id) == 0; };
  if(missing("BatteryOK"))
    f.registerNodeType<BatteryOK>("BatteryOK", w);
  if(missing("IsLocalised"))
    f.registerNodeType<IsLocalised>("IsLocalised", w);
  if(missing("Relocalise"))
    f.registerNodeType<Relocalise>("Relocalise", w);
  if(missing("ComputePath"))
    f.registerNodeType<ComputePath>("ComputePath", w);
  if(missing("FollowPath"))
    f.registerNodeType<FollowPath>("FollowPath", w);
  if(missing("Wait"))
    f.registerNodeType<Wait>("Wait", w);
  if(missing("ReturnToBase"))
    f.registerNodeType<ReturnToBase>("ReturnToBase", w);
}
