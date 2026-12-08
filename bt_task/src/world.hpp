// Simulated world for the bt_task exercise. Members do NOT need to read this file.
#pragma once
#include <cstdio>
#include <map>
#include <memory>
#include <string>
#include <vector>

struct Event
{
  int tick;
  std::string kind;  // e.g. "compute_ok", "follow_done", "wait_done"
  std::string text;  // human readable
};

struct Scenario
{
  std::string name;
  std::string description;
  double battery = 100.0;           // % at start
  double drain = 0.5;               // % lost per tick while driving
  bool localised = true;            // is the rover localised at start?
  std::map<std::string, int> blocked;  // goal -> number of Wait actions needed before the path clears
};

inline std::vector<Scenario> allScenarios()
{
  std::vector<Scenario> s;
  {
    Scenario x;
    x.name = "normal";
    x.description = "Everything works. The rover is localised and no path is blocked.";
    s.push_back(x);
  }
  {
    Scenario x;
    x.name = "lost";
    x.description = "The rover starts NOT localised.";
    x.localised = false;
    s.push_back(x);
  }
  {
    Scenario x;
    x.name = "blocked";
    x.description = "No path to wp2 until the rover has waited once.";
    x.blocked["wp2"] = 1;
    s.push_back(x);
  }
  {
    Scenario x;
    x.name = "stuck";
    x.description = "wp3 is blocked for good. The mission must still finish.";
    x.blocked["wp3"] = 999;
    s.push_back(x);
  }
  {
    Scenario x;
    x.name = "battery";
    x.description = "The battery runs low while driving to wp2.";
    x.battery = 33.0;
    x.drain = 3.0;
    s.push_back(x);
  }
  return s;
}

struct World
{
  Scenario sc;
  double battery = 100.0;
  bool localised = true;
  bool at_base = false;
  int tick = 0;
  bool verbose = false;
  std::string goal;  // goal of the most recent ComputePath
  std::map<std::string, int> waits;
  std::vector<std::string> visited;
  std::vector<Event> events;

  explicit World(const Scenario& s) : sc(s), battery(s.battery), localised(s.localised) {}

  void log(const std::string& kind, const std::string& text)
  {
    events.push_back({tick, kind, text});
    if(verbose)
    {
      std::printf("  [tick %3d] %s\n", tick, text.c_str());
    }
  }

  int count(const std::string& kind) const
  {
    int n = 0;
    for(const auto& e : events)
    {
      if(e.kind == kind)
      {
        n++;
      }
    }
    return n;
  }

  int firstIndex(const std::string& kind) const
  {
    for(size_t i = 0; i < events.size(); i++)
    {
      if(events[i].kind == kind)
      {
        return static_cast<int>(i);
      }
    }
    return -1;
  }

  bool isBlocked(const std::string& g) const
  {
    auto it = sc.blocked.find(g);
    if(it == sc.blocked.end())
    {
      return false;
    }
    auto w = waits.find(g);
    int waited = (w == waits.end()) ? 0 : w->second;
    return waited < it->second;
  }
};

using WorldPtr = std::shared_ptr<World>;
