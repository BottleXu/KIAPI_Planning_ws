^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package manual_lane_change_controller
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

Forthcoming
-----------
* feat: add manual_lane_change_controller package
  * add corridor_search library: search the corridor ahead of ego with lanelet2 possiblePaths
    (straight-first branch policy, lane change retry at dead ends)
  * add goal_guard node: relay the mission route to the behavior planner with goal_pose moved to
    the end of the corridor when the corridor is extended past the mission goal
