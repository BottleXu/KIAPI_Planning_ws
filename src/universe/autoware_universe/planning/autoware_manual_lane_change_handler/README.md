# Manual Lane Change Handler

## Purpose

`Manual Lane Change Handler` helps shift the preferred-primitives of a route to the left or right. A manual lane-change handler rviz plugin is also available for use for the user.

### Example for using the Manual Lane Change Handler

Service call to shift the preferred-lanes to the left

```bash
ros2 service call /planning/mission_planning/manual_lane_change_handler/set_preferred_lane tier4_external_api_msgs/srv/SetPreferredLane lane_change_direction:\ 0\
```

### Services

| Name                                                                                 | Type                                         | Description            |
| ------------------------------------------------------------------------------------ | -------------------------------------------- | ---------------------- |
| `/planning/manual_lane_change_handler/manual_lane_change_handler/set_preferred_lane` | tier4_external_api_msgs/srv/SetPreferredLane | preferred-lane request |

### Subscriptions

| Name                                                                                                           | Type                                        | Description                                                                                                                                           |
| -------------------------------------------------------------------------------------------------------------- | ------------------------------------------- | ----------------------------------------------------------------------------------------------------------------------------------------------------- |
| `input/odometry`                                                                                               | nav_msgs/msg/Odometry                       | vehicle odometry                                                                                                                                      |
| `/planning/mission_planning/route`                                                                             | autoware_planning_msgs/msg/LaneletRoute     | current lanelet route                                                                                                                                 |
| `/planning/scenario_planning/lane_driving/behavior_planning/behavior_path_planner/output/is_reroute_available` | tier4_planning_msgs/msg/RerouteAvailability | Availability to reroute generally published by the behavior_path_planner. The `set_preferred_lane` service will be denied when this topic is `false`. |

### Publications

| Name                         | Type                                            | Description                               |
| ---------------------------- | ----------------------------------------------- | ----------------------------------------- |
| `~/debug/processing_time_ms` | autoware_internal_debug_msgs/msg/Float64Stamped | processing time for lane change for debug |
| `~/debug/route_marker`       | visualization_msgs/msg/MarkerArray              | route marker for debug                    |
| `~/debug/goal_footprint`     | visualization_msgs/msg/MarkerArray              | goal footprint for debug                  |

## Service client

| Service Name         | Description                           |
| -------------------- | ------------------------------------- |
| ~/set_preferred_lane | The service to set the preferred lane |

## Registered Servers

| Service Name                                                       | Description                                |
| ------------------------------------------------------------------ | ------------------------------------------ |
| /planning/mission_planning/mission_planner/set_preferred_primitive | The service to set the preferred primitive |

### Setting Preferred Lane

This service allows for shifting the current preferred lane to the left or right, or reverting to the default preferred lane received from the route planner.
As the vehicle moves, the shifting is done relative to the current preferred lane.

Based on certain criteria, shifting may be rejected, as in the following cases:

1. Left or Right shift is not available due to no lane being present to shift to
2. The next segment is a turn or the very last lane - this is to ensure that we can navigate the enter path and end up at the goal
3. The reroute availability provided by the behavior_path_planner is `false`

### Route corridor extension (lane change near / past the goal)

When a LEFT/RIGHT shift is requested within `corridor.forward_length` of the mission goal, or while
a shift is active and ego approaches the end of the route, the handler rebuilds the route segments
from ego forward and sends them with `set_preferred_primitive` (`segments` field). The mission
planner replaces the segments of the same route (same UUID); `goal_pose` is not changed.

- The corridor is searched by `manual_lane_change_controller::search_corridor` (see the
  `manual_lane_change_controller` README for the branch / dead-end policy).
- The refresh is skipped while ego is inside the route and the remaining route length is larger
  than `corridor.refresh_margin`, and when the rebuilt segments are identical to the current ones.
- While DA keep is active and turn preference is not active, the proactive refresh uses a
  velocity-scaled ratio to increase `forward_length` and `refresh_margin`, and to shorten
  `refresh_interval`.
- The behavior planner receives the route through `manual_lane_change_controller` `goal_guard`,
  which moves the goal to the corridor end so that the vehicle does not stop at the original goal.

### Route area expansion without duplicated lanelets

Segments are widened with adjacent lanes (including same-root lanelets at intersections), but a
lanelet is listed in one segment only: the segment where it is preferred, otherwise the first
segment listing it. A lanelet in two segments would make the route looped. If a looped route is
still detected, the duplicated lanelet and both segments are logged.

### Turn lane ahead of the shifted lane

The shifted preferred is propagated forward, but never onto / away from a turn lane. When the
propagation stops at a turn lane segment, the preferred of the segment before it is returned to
the lane that leads into the turn lane (the original route lane is preferred), so the preferred
chain stays connected and the behavior planner changes lanes back before the intersection.
Segments are returned backwards from the turn lane until their length reaches
`turn_return.min_return_length`; the ego segment always keeps the requested lane.

The request is rejected when:

- `turn_return.reject_when_next_is_turn` is true and the segment after ego is a turn lane.
- `turn_return.enable` is false and the shifted lane does not lead into the turn lane.
- ego is closer than `turn_return.min_distance_to_turn` to the turn lane.
- the returned segments would reach the ego segment before `turn_return.min_return_length`, or no
  lane leads into the turn lane.

With `turn_return.reject_when_next_is_turn: false`, a shift right before a turn lane is accepted
only when the shifted lane leads into the same turn lane; otherwise there is no segment left to
return in and the request is still rejected.

### AUTO

AUTO is a one-shot request that brings back the original goal and stops the corridor extension
until the next LEFT/RIGHT request.

- Ego inside the original route area and before the original goal: the mission planner restores
  the saved original route (`set_preferred_primitive` with `reset`).
- Ego outside the original route area or past the original goal: a new route to the original goal
  is requested from `reroute_service` (new UUID). The result is logged; the reroute can be refused
  by the mission planner (e.g. reroute safety check in autonomous mode).

### Parameters

| Name                                    | Type   | Default                                  | Description                                                                 |
| --------------------------------------- | ------ | ---------------------------------------- | --------------------------------------------------------------------------- |
| `force_behavior_planner_on_lane_change` | bool   | false                                    | dual planner: select the behavior planner when a lane change is requested   |
| `select_planner_service`                | string | /planning/planner_selector/select_planner | planner selector service name                                               |
| `reroute_service`                       | string | /planning/set_waypoint_route             | service used by AUTO to reroute to the original goal                        |
| `corridor.forward_length`               | double | 450.0                                    | [m] corridor length searched ahead of ego; also the "near goal" distance    |
| `corridor.refresh_margin`               | double | 200.0                                    | [m] corridor is refreshed only when the remaining route length is below it  |
| `corridor.refresh_interval`             | double | 2.0                                      | [s] minimum interval between corridor refresh attempts                      |
| `corridor.max_path_candidates`          | int    | 256                                      | maximum number of candidate paths evaluated by the corridor search          |
| `corridor.velocity_ref`                 | double | 10.0                                     | [m/s] reference speed used for proactive velocity-scaled corridor extension |
| `corridor.velocity_extension_gain`      | double | 1.0                                      | gain for ratio `1 + gain * (v / velocity_ref)`                             |
| `corridor.extension_ratio_min`          | double | 1.0                                      | lower clamp of the proactive velocity extension ratio                       |
| `corridor.extension_ratio_max`          | double | 2.0                                      | upper clamp of the proactive velocity extension ratio                       |
| `turn_return.enable`                    | bool   | true                                     | return to the lane entering the turn lane; false rejects such requests      |
| `turn_return.reject_when_next_is_turn`  | bool   | true                                     | reject a shift when the segment after ego is a turn lane                    |
| `turn_return.min_distance_to_turn`      | double | 50.0                                     | [m] reject when ego is closer than this to the turn lane                    |
| `turn_return.min_return_length`         | double | 30.0                                     | [m] minimum length of the segments returned to the turn-entering lane       |

```plantuml
@startuml
title process_lane_change_request

start
:Compute override_direction from request;

if (override_direction == AUTO) then (yes)
  if (currently in lane-change override) then (yes)
    :revert to original route;
    stop
  else (no)
    :do nothing;
    stop
  endif
else (no)
  if (has a route been set?) then (yes)
    :find initial segment;
    while (not penultimate segment) is (yes)
      if (shift unavailable\nor next segment is turn?) then (yes)
        --> while (not penultimate segment)   ' continue
      else (no)
        if (left-shift requested and possible) then (yes)
          :shift left;
        elseif (right-shift requested and possible) then (yes)
          :shift right;
        endif
        --> while (not penultimate segment)   ' jump back instead of implicit join
      endif
    endwhile (no)
    stop

  else (no)
    :do nothing;
    stop
  endif
endif
@enduml
```
