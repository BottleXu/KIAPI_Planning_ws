# manual_lane_change_controller

## Purpose

Support package for `autoware_manual_lane_change_handler` when a manual lane change is kept past the
mission goal. It provides:

1. `corridor_search` library: searches the lanelet corridor ahead of ego used to extend the route
   area (drivable area) in front of the vehicle.
2. `goal_guard` node: relays the mission route to the behavior planner and moves `goal_pose` to the
   end of the extended corridor, so that the behavior planner (goal planner) does not stop at the
   original mission goal.

The mission route published by the mission planner keeps the original goal (RViz goal marker,
`echo_back_goal_pose` and arrival checking are unchanged). Only the copy sent to the behavior
planner is modified.

```text
mission_planner ──/planning/mission_planning/route──┬──> goal_guard ──/planning/mission_planning/behavior_route──> behavior_path_planner
                                                     └──> other subscribers (unchanged goal)
manual_lane_change_handler ──set_preferred_primitive(segments)──> mission_planner
          └── corridor_search (library)
```

## corridor_search

```cpp
#include <manual_lane_change_controller/corridor_search.hpp>

std::vector<manual_lane_change_controller::CorridorStep> search_corridor(
  const autoware::route_handler::RouteHandler & route_handler,
  const lanelet::ConstLanelet & start, const geometry_msgs::msg::Pose & ego_pose,
  const std::unordered_set<int64_t> & route_lanelet_ids,
  const manual_lane_change_controller::CorridorSearchParams & params);
```

Candidate paths starting at `start` are enumerated with `lanelet2` `RoutingGraph::possiblePaths`
(routing cost limit = `forward_length` + ego offset on `start`, at most `max_path_candidates`
candidates).

- Branch policy (straight first): candidates are compared by
  1. reaching `forward_length` ahead of ego,
  2. if none reaches: longer reach,
  3. larger overlap with the current route lanelets,
  4. fewer turn lanelets (`turn_direction` = `left` / `right`),
  5. fewer lane changes,
  6. smaller accumulated heading change.
- Dead-end policy (lane change allowed): the search first runs without lane changes. If no
  candidate reaches `forward_length` (dead end), it is retried with lane changes allowed, and the
  best candidate is used. If still nothing reaches, the longest candidate is used.
- Consecutive laterally adjacent lanelets (a lane change) are collapsed into one `CorridorStep`:
  `preferred` is the lane change target and `lateral_from` holds the lanelets left behind. The
  caller builds one route segment per step.
- Returns an empty vector when fewer than 2 steps are found.

`lanelet_end_pose(lanelet)` returns the end point of the lanelet centerline with the heading of the
last centerline segment.

## goal_guard

For every received route (and again when the map arrives), the last route segment is checked:

- If the mission `goal_pose` lies inside any lane primitive of the last segment, the route is
  relayed unchanged (normal route, or corridor not extended past the goal).
- Otherwise (corridor extended past the goal) the route is relayed with `goal_pose` replaced by
  `lanelet_end_pose` of the last segment's preferred lanelet. The route UUID is kept, so the
  behavior planner treats it as the same route.
- Routes whose last segment is an area, routes received before the map, and `enable: false` are
  relayed unchanged.

The node is stateless: when the corridor is restored to the original route (AUTO), the original
goal is relayed again.

### Inputs / Outputs

| Name                 | Type                                     | Description                                         |
| -------------------- | ---------------------------------------- | --------------------------------------------------- |
| `~/input/route`      | autoware_planning_msgs/msg/LaneletRoute  | mission route (transient local)                     |
| `~/input/vector_map` | autoware_map_msgs/msg/LaneletMapBin      | lanelet map (transient local)                       |
| `~/output/route`     | autoware_planning_msgs/msg/LaneletRoute  | route for the behavior planner (transient local)    |

Default remaps in `launch/goal_guard.launch.xml`: `/planning/mission_planning/route`,
`/map/vector_map`, `/planning/mission_planning/behavior_route`.

### Parameters

| Name     | Type | Default | Description                                     |
| -------- | ---- | ------- | ----------------------------------------------- |
| `enable` | bool | true    | When false, the mission route is relayed as is. |

## Related parameters (autoware_manual_lane_change_handler)

`config/manual_lane_change_handler.param.yaml` of the handler:

| Name                           | Default | Description                                                                 |
| ------------------------------ | ------- | --------------------------------------------------------------------------- |
| `corridor.forward_length`      | 450.0   | [m] corridor length searched ahead of ego; also the "near goal" distance    |
| `corridor.refresh_margin`      | 200.0   | [m] corridor is refreshed only when the remaining route length is below it  |
| `corridor.refresh_interval`    | 2.0     | [s] minimum interval between corridor refresh attempts                      |
| `corridor.max_path_candidates` | 256     | maximum number of candidate paths evaluated by `search_corridor`            |

## Launch

`tier4_planning_launch/launch/planning.launch.xml` starts `goal_guard` in the `mission_planning`
namespace and passes `/planning/mission_planning/behavior_route` to the behavior planner
(`behavior_input_route_topic_name` of `scenario_planning.launch.xml` / `lane_driving.launch.xml`,
`input_route_topic_name` of `behavior_planning.launch.xml`). The defaults of those arguments keep
`/planning/mission_planning/route`.
