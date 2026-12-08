# Behavior Tree Task: Mission XML

Mind Cloud | Navigation Subteam

## Goal
Design the behavior tree for a simulated rover mission, organised like
NavForge: Perception, Planning and Control. You write ONLY the XML file
`mission.xml`. There is no C++ to write: all the nodes are provided as
stand-ins. Later, you will replace them with your real NavForge nodes and
your tree will keep working (see SWAP.md).


## What you get
Package `bt_task` with:
    mission.xml    your file to fill in (the layout is started for you)
    models.xml     node list to import into Groot2
    run_mission    runs your tree in a simulated world and checks it
    SWAP.md        how to replace the stand-in nodes with real ones, later

## Setup
Copy `bt_task` into the `src/` folder of your workspace, then:

    sudo apt install ros-jazzy-behaviortree-cpp     # only if not installed
    cd ~/your_ws
    colcon build --packages-select bt_task
    source install/setup.bash

## Run it
    ros2 run bt_task run_mission src/bt_task/mission.xml                    # all 6 checks
    ros2 run bt_task run_mission src/bt_task/mission.xml --scenario battery # watch one, step by step
    ros2 run bt_task run_mission --list                                     # list the scenarios

You don't need to rebuild after editing mission.xml. Just run it again.

## The mission
The rover must visit three waypoints, in this order: wp1, wp2, wp3.

1. LAYERS     Build the tree like NavForge, with three subtrees called
              Perception, Planning and Control, all used by MainTree:
                Perception  holds the localisation steps
                Planning    holds ComputePath (and its retries)
                Control     holds FollowPath
2. LOCALISE   Before moving, make sure the rover is localised.
              If it is not, relocalise first.
3. DRIVE      For each waypoint, plan a path, then follow it.
4. NO PATH    If no path can be found, wait, then plan again.
              Try again up to 2 more times (3 tries in total).
5. SKIP       If a waypoint still fails, skip it and continue with the next one.
              The mission is still a success.
6. BATTERY    If the battery gets low at ANY moment, stop driving immediately
              and return to base.

## Nodes you can use
Conditions (answer immediately with SUCCESS or FAILURE):
    BatteryOK       SUCCESS while the battery is above 20%
    IsLocalised     SUCCESS if the rover knows where it is

Actions (take time, so they return RUNNING first):
    Relocalise      makes the rover localised
    ComputePath     in: goal, out: path. Instant. FAILS if no path can be found
    FollowPath      in: path. Drives along the path and drains the battery
    Wait            waits a few ticks. A blocked path may clear while you wait
    ReturnToBase    drives home

Goals are written as text: goal="wp1"
ComputePath writes the path to the blackboard, FollowPath reads it:
    <ComputePath goal="wp1" path="{path}"/>
    <FollowPath path="{path}"/>

Built-in nodes (see the BehaviorTree.CPP docs):
    Sequence, Fallback, ReactiveSequence, ReactiveFallback
    RetryUntilSuccessful, ForceSuccess, ForceFailure, Inverter, Timeout
    AlwaysSuccess, AlwaysFailure

## Hints
- Design on paper or in Groot2 first. Write the XML last.
- Get ONE waypoint working first, then reuse it for all three with a SubTree.
- Subtree values: goal="wp1" passes a fixed value, path="{path}" shares a
  blackboard entry with the subtree.
- A plain Sequence checks a condition only once. Which node checks it again on
  every tick?
- Think about what each node returns when its child fails or is still running.
- When a scenario fails, run it alone with --scenario <name> and read the steps.

## Groot2 (optional but recommended)
1. Open Groot2 and import `models.xml` with the "Import Models" button.
2. Open your mission.xml to see and edit the tree.
3. To watch it run, use Monitor mode (localhost, port 1667) and start with:
       ros2 run bt_task run_mission src/bt_task/mission.xml --scenario battery --groot
   Live monitoring may be limited in your Groot2 version. If so, you can still
   design the tree in the editor and run it from the terminal.

## What to submit
1. mission.xml
2. A screenshot of your tree in Groot2
3. A screenshot of the terminal showing "6/6 checks passed"
4. Short answers (2 to 4 sentences each):
   a) Where did you use ReactiveSequence (or ReactiveFallback), and why not a
      plain Sequence?
   b) Which decorators did you use, and what would break without each one?
   c) When you later replace a stand-in node with your real NavForge node,
      what must stay the same, and what does not need to change?

Send them to: [WHERE TO SUBMIT]

Keep your mission.xml. It is a good starting point for the NavForge
Behavior Tree bonus (XML only).
