// run_mission: runs your mission.xml in a simulated world and checks the result.
// Members do NOT need to read this file.
#include <algorithm>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

#include <behaviortree_cpp/xml_parsing.h>

#include "nodes.hpp"

#if __has_include(<behaviortree_cpp/loggers/groot2_publisher.h>)
#include <behaviortree_cpp/loggers/groot2_publisher.h>
#define HAVE_GROOT2 1
#else
#define HAVE_GROOT2 0
#endif

namespace
{
const char* kUsage =
    "Usage: run_mission <mission.xml> [options]\n"
    "\n"
    "  --check              run all scenarios and report PASS / FAIL (default)\n"
    "  --scenario <name>    run one scenario and print every step\n"
    "  --list               list the scenarios\n"
    "  --groot              publish the running tree to Groot2 (use with --scenario)\n"
    "  --tick-ms <n>        pause between ticks (default 0, or 300 with --groot)\n"
    "  --max-ticks <n>      give up after n ticks (default 400)\n"
    "  --plugin <file.so>   load real nodes that replace the stub nodes with the same ID\n"
    "                       (runs one scenario without the checks, see SWAP.md)\n"
    "  --dump-models <file> write the node models XML that Groot2 imports\n";

struct RunResult
{
  bool loaded = false;
  std::string error;
  BT::NodeStatus status = BT::NodeStatus::IDLE;
  bool timeout = false;
  int ticks = 0;
  WorldPtr world;
};

RunResult runScenario(const std::string& file, const Scenario& sc, bool verbose, bool groot,
                      int tick_ms, int max_ticks, const std::vector<std::string>& plugins = {})
{
  RunResult r;
  r.world = std::make_shared<World>(sc);
  r.world->verbose = verbose;
  try
  {
    BT::BehaviorTreeFactory factory;
    for(const auto& plugin : plugins)
    {
      factory.registerFromPlugin(plugin);
    }
    registerNodes(factory, r.world);
    BT::Tree tree = factory.createTreeFromFile(file);
    r.loaded = true;

#if HAVE_GROOT2
    std::unique_ptr<BT::Groot2Publisher> publisher;
    if(groot)
    {
      publisher = std::make_unique<BT::Groot2Publisher>(tree);
      std::cout << "Groot2: connect in Monitor mode (localhost, port 1667). Starting in 4 s...\n";
      std::this_thread::sleep_for(std::chrono::seconds(4));
    }
#else
    if(groot)
    {
      std::cout << "This build has no Groot2 support, running without it.\n";
    }
#endif

    while(r.ticks < max_ticks)
    {
      r.world->tick = r.ticks;
      r.status = tree.tickOnce();
      r.ticks++;
      if(r.status != BT::NodeStatus::RUNNING)
      {
        break;
      }
      if(tick_ms > 0)
      {
        tree.sleep(std::chrono::milliseconds(tick_ms));
      }
    }
    if(r.status == BT::NodeStatus::RUNNING)
    {
      r.timeout = true;
      tree.haltTree();
    }
#if HAVE_GROOT2
    if(groot)
    {
      std::cout << "Tree finished. Press Enter to close the Groot2 connection.\n";
      std::cin.get();
    }
#endif
  }
  catch(const std::exception& e)
  {
    r.error = e.what();
  }
  return r;
}

std::string join(const std::vector<std::string>& v)
{
  std::string s;
  for(size_t i = 0; i < v.size(); i++)
  {
    s += (i ? ", " : "") + v[i];
  }
  return s.empty() ? "nothing" : s;
}

// The tree must be organised like NavForge: Perception, Planning and Control subtrees.
std::vector<std::string> checkStructure(const std::string& file)
{
  std::vector<std::string> p;
  BT::BehaviorTreeFactory factory;
  registerNodes(factory, std::make_shared<World>(Scenario{}));
  BT::Tree tree = factory.createTreeFromFile(file);
  auto add = [&p](const std::string& msg) {
    if(std::find(p.begin(), p.end(), msg) == p.end())
    {
      p.push_back(msg);
    }
  };
  auto require = [&](const std::string& tree_id, const std::vector<std::string>& needed) {
    bool used = false;
    for(const auto& st : tree.subtrees)
    {
      if(st->tree_ID != tree_id)
      {
        continue;
      }
      used = true;
      for(const auto& need : needed)
      {
        bool found = false;
        for(const auto& n : st->nodes)
        {
          found = found || n->registrationName() == need;
        }
        if(!found)
        {
          add("the '" + tree_id + "' subtree should contain a " + need + " node");
        }
      }
    }
    if(!used)
    {
      add("the mission never uses a subtree called '" + tree_id + "'");
    }
  };
  require("Perception", {"IsLocalised", "Relocalise"});
  require("Planning", {"ComputePath"});
  require("Control", {"FollowPath"});
  return p;
}

// Returns the list of problems. Empty means the scenario passed.
std::vector<std::string> verify(const Scenario& sc, const RunResult& r, int max_ticks)
{
  std::vector<std::string> p;
  const World& w = *r.world;
  const std::vector<std::string> all = {"wp1", "wp2", "wp3"};

  if(r.timeout)
  {
    p.push_back("the tree was still RUNNING after " + std::to_string(max_ticks) +
                " ticks (an endless retry or loop?)");
  }
  auto expectVisited = [&](const std::vector<std::string>& exp) {
    if(w.visited != exp)
    {
      p.push_back("expected the rover to reach [" + join(exp) + "] but it reached [" +
                  join(w.visited) + "]");
    }
  };
  auto expectSuccess = [&]() {
    if(!r.timeout && r.status != BT::NodeStatus::SUCCESS)
    {
      p.push_back("the mission should finish with SUCCESS but finished with " +
                  BT::toStr(r.status));
    }
  };

  if(sc.name == "normal")
  {
    expectVisited(all);
    expectSuccess();
    if(w.count("relocalise_start") > 0)
    {
      p.push_back("the rover was already localised, Relocalise should not run");
    }
    if(w.at_base)
    {
      p.push_back("the rover went back to base although the battery was fine");
    }
  }
  else if(sc.name == "lost")
  {
    expectVisited(all);
    expectSuccess();
    int reloc = w.firstIndex("relocalise_done");
    int plan = std::min(w.firstIndex("compute_ok") < 0 ? 1 << 20 : w.firstIndex("compute_ok"),
                        w.firstIndex("compute_fail") < 0 ? 1 << 20 : w.firstIndex("compute_fail"));
    if(reloc < 0)
    {
      p.push_back("the rover never finished relocalising");
    }
    else if(reloc > plan)
    {
      p.push_back("the rover started planning before it was localised");
    }
    if(w.count("relocalise_start") > 1)
    {
      p.push_back("Relocalise ran more than once");
    }
  }
  else if(sc.name == "blocked")
  {
    expectVisited(all);
    expectSuccess();
    if(w.count("wait_done") == 0)
    {
      p.push_back("the rover never waited before trying again");
    }
  }
  else if(sc.name == "stuck")
  {
    expectVisited({"wp1", "wp2"});
    expectSuccess();
    if(w.at_base)
    {
      p.push_back("the rover went back to base. When a waypoint cannot be reached it should be skipped and the mission should carry on");
    }
  }
  else if(sc.name == "battery")
  {
    expectVisited({"wp1"});
    if(!w.at_base)
    {
      p.push_back("the rover should have returned to base when the battery got low");
    }
    if(w.count("follow_halted") == 0)
    {
      p.push_back("the rover kept driving after the battery got low, FollowPath should be "
                  "halted at once");
    }
  }
  return p;
}
}  // namespace

int main(int argc, char** argv)
{
  std::string file, scenario_name, dump_file;
  std::vector<std::string> plugins;
  bool check = false, list = false, groot = false;
  int tick_ms = -1, max_ticks = 400;

  for(int i = 1; i < argc; i++)
  {
    std::string a = argv[i];
    auto next = [&]() -> std::string {
      if(i + 1 >= argc)
      {
        std::cerr << "Missing value after " << a << "\n" << kUsage;
        std::exit(2);
      }
      return argv[++i];
    };
    if(a == "--check")
      check = true;
    else if(a == "--list")
      list = true;
    else if(a == "--groot")
      groot = true;
    else if(a == "--scenario")
      scenario_name = next();
    else if(a == "--tick-ms")
      tick_ms = std::stoi(next());
    else if(a == "--max-ticks")
      max_ticks = std::stoi(next());
    else if(a == "--dump-models")
      dump_file = next();
    else if(a == "--plugin")
      plugins.push_back(std::filesystem::absolute(next()).string());
    else if(a == "--help" || a == "-h")
    {
      std::cout << kUsage;
      return 0;
    }
    else if(!a.empty() && a[0] == '-')
    {
      std::cerr << "Unknown option " << a << "\n" << kUsage;
      return 2;
    }
    else
      file = a;
  }

  const auto scenarios = allScenarios();

  if(list)
  {
    for(const auto& s : scenarios)
    {
      std::printf("  %-8s %s\n", s.name.c_str(), s.description.c_str());
    }
    return 0;
  }

  if(!dump_file.empty())
  {
    BT::BehaviorTreeFactory factory;
    registerNodes(factory, std::make_shared<World>(scenarios.front()));
    std::ofstream(dump_file) << BT::writeTreeNodesModelXML(factory);
    std::cout << "Wrote " << dump_file << "\n";
    return 0;
  }

  if(file.empty())
  {
    std::cerr << kUsage;
    return 2;
  }

  // BT.CPP 4.6 cannot load a bare relative file name, so make it absolute.
  if(!std::filesystem::exists(file))
  {
    std::cerr << "File not found: " << file << "\n";
    return 2;
  }
  file = std::filesystem::absolute(file).string();

  // ------------------------------------------------------ single scenario
  if(!plugins.empty() && scenario_name.empty())
  {
    scenario_name = "normal";
  }
  if(!scenario_name.empty())
  {
    auto it = std::find_if(scenarios.begin(), scenarios.end(),
                           [&](const Scenario& s) { return s.name == scenario_name; });
    if(it == scenarios.end())
    {
      std::cerr << "Unknown scenario '" << scenario_name << "'. Use --list.\n";
      return 2;
    }
    std::printf("Scenario '%s': %s\n\n", it->name.c_str(), it->description.c_str());
    if(groot && tick_ms < 0)
    {
      tick_ms = 300;
    }
    auto r = runScenario(file, *it, true, groot, std::max(tick_ms, 0), max_ticks, plugins);
    if(!r.loaded || !r.error.empty())
    {
      std::cerr << "\nERROR: " << r.error << "\n";
      return 1;
    }
    std::printf("\nFinished: %s after %d ticks\n", r.timeout ? "TIMEOUT" : BT::toStr(r.status).c_str(),
                r.ticks);
    std::printf("Reached: %s | at base: %s | battery: %.0f%%\n", join(r.world->visited).c_str(),
                r.world->at_base ? "yes" : "no", r.world->battery);
    if(!plugins.empty())
    {
      std::printf("Checks are skipped when real nodes are loaded with --plugin.\n");
      return 0;
    }
    auto problems = verify(*it, r, max_ticks);
    if(problems.empty())
    {
      std::printf("Check: PASS\n");
      return 0;
    }
    std::printf("Check: FAIL\n");
    for(const auto& s : problems)
    {
      std::printf("  - %s\n", s.c_str());
    }
    return 1;
  }

  // ------------------------------------------------------- all scenarios
  (void)check;
  std::printf("bt_task checker: %s\n\n", file.c_str());
  int passed = 0;
  const int total = static_cast<int>(scenarios.size()) + 1;
  try
  {
    auto problems = checkStructure(file);
    std::printf("[%s] %-8s Perception, Planning and Control subtrees\n",
                problems.empty() ? "PASS" : "FAIL", "layers");
    for(const auto& s : problems)
    {
      std::printf("         - %s\n", s.c_str());
    }
    passed += problems.empty() ? 1 : 0;
  }
  catch(const std::exception& e)
  {
    std::printf("Could not load your tree:\n  %s\n", e.what());
    return 1;
  }
  for(const auto& sc : scenarios)
  {
    auto r = runScenario(file, sc, false, false, 0, max_ticks);
    if(!r.loaded || !r.error.empty())
    {
      std::printf("Could not run your tree:\n  %s\n", r.error.c_str());
      return 1;
    }
    auto problems = verify(sc, r, max_ticks);
    std::printf("[%s] %-8s %s\n", problems.empty() ? "PASS" : "FAIL", sc.name.c_str(),
                sc.description.c_str());
    for(const auto& s : problems)
    {
      std::printf("         - %s\n", s.c_str());
    }
    passed += problems.empty() ? 1 : 0;
  }
  std::printf("\n%d/%d checks passed", passed, total);
  if(passed < total)
  {
    std::printf("  (debug a scenario with: --scenario <name>)");
  }
  std::printf("\n");
  return passed == total ? 0 : 1;
}
