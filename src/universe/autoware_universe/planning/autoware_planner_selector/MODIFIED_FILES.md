# Modified / added files

File list for the dual path planner selector work (`planning_setting:=dual_planner`).

Paths are relative to the Autoware workspace root (`autoware/`).

## Added — `autoware_planner_selector`

| File | Role |
| --- | --- |
| `src/universe/autoware_universe/planning/autoware_planner_selector/package.xml` | Package manifest |
| `src/universe/autoware_universe/planning/autoware_planner_selector/CMakeLists.txt` | Build |
| `src/universe/autoware_universe/planning/autoware_planner_selector/README.md` | Package documentation |
| `src/universe/autoware_universe/planning/autoware_planner_selector/MODIFIED_FILES.md` | This file list |
| `src/universe/autoware_universe/planning/autoware_planner_selector/srv/SelectPlanner.srv` | Switch service definition |
| `src/universe/autoware_universe/planning/autoware_planner_selector/include/autoware/planner_selector/node.hpp` | Node header |
| `src/universe/autoware_universe/planning/autoware_planner_selector/src/node.cpp` | Trajectory / turn mux + service |
| `src/universe/autoware_universe/planning/autoware_planner_selector/config/planner_selector.param.yaml` | Parameters |
| `src/universe/autoware_universe/planning/autoware_planner_selector/schema/planner_selector.schema.json` | Parameter schema |
| `src/universe/autoware_universe/planning/autoware_planner_selector/launch/planner_selector.launch.xml` | Node launch + remaps |

## Added — `autoware_planner_selector_rviz_plugin`

| File | Role |
| --- | --- |
| `src/universe/autoware_universe/visualization/autoware_planner_selector_rviz_plugin/package.xml` | Package manifest |
| `src/universe/autoware_universe/visualization/autoware_planner_selector_rviz_plugin/CMakeLists.txt` | Build |
| `src/universe/autoware_universe/visualization/autoware_planner_selector_rviz_plugin/plugins/plugin_description.xml` | pluginlib export |
| `src/universe/autoware_universe/visualization/autoware_planner_selector_rviz_plugin/src/planner_selector_panel.hpp` | Panel header |
| `src/universe/autoware_universe/visualization/autoware_planner_selector_rviz_plugin/src/planner_selector_panel.cpp` | Behavior / Diffusion buttons → service |

## Modified — launch / integration (`autoware_launch`)

| File | Change summary |
| --- | --- |
| `src/launcher/autoware_launch/tier4_universe_launch/tier4_planning_launch/launch/planning.launch.xml` | `dual_planner` flags; launch both stacks + selector; validator input remap |
| `src/launcher/autoware_launch/tier4_universe_launch/tier4_planning_launch/launch/scenario_planning/lane_driving/behavior_planning/behavior_planning.launch.xml` | `output_turn_indicators` arg / remap |
| `src/launcher/autoware_launch/tier4_universe_launch/tier4_planning_launch/launch/learning_based_planning/diffusion_planner.launch.xml` | `output_turn_indicators`; `launch_dummy_velocity_smoother` for dual mode |
| `src/launcher/autoware_launch/tier4_universe_launch/tier4_planning_launch/launch/scenario_planning/lane_driving.launch.xml` | Pass-through / dual-related launch args |
| `src/launcher/autoware_launch/tier4_universe_launch/tier4_planning_launch/launch/scenario_planning/scenario_planning.launch.xml` | Pass-through / dual-related launch args |
| `src/launcher/autoware_launch/tier4_universe_launch/tier4_planning_launch/package.xml` | `exec_depend` on `autoware_planner_selector` |
| `src/launcher/autoware_launch/autoware_launch/launch/autoware.launch.xml` | `planning_setting` includes `dual_planner` |
| `src/launcher/autoware_launch/autoware_launch/launch/planning_simulator.launch.xml` | Pass `planning_setting` (default may be `dual_planner`) |
| `src/launcher/autoware_launch/autoware_launch/launch/e2e_simulator.launch.xml` | `planning_setting` plumbing |
| `src/launcher/autoware_launch/autoware_launch/launch/components/tier4_planning_component.launch.xml` | `dual_planner` description / pass-through |
| `src/launcher/autoware_launch/autoware_launch/launch/components/tier4_system_component.launch.xml` | Diagnostic graph path for `dual_planner` |
| `src/launcher/autoware_launch/autoware_launch/rviz/autoware.rviz` | Includes `PlannerSelectorPanel` in default layout |

## Build packages

```bash
colcon build --packages-select \
  autoware_planner_selector \
  autoware_planner_selector_rviz_plugin \
  tier4_planning_launch \
  autoware_launch
```
