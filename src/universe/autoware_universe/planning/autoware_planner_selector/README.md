# autoware_planner_selector

Runtime selector between **behavior** (rule-based) and **diffusion** planning trajectories.

Both planner stacks run independently. This node muxes their final trajectories and turn-indicator commands, and switches the active output via a ROS 2 service (or the companion RViz panel).

## Design

Path-level merging is not possible: behavior produces `PathWithLaneId` through the scenario / velocity-smoother pipeline, while diffusion produces `Trajectory` through the neural-network planner. Switching is therefore done **after** both stacks have produced a `Trajectory`.

```text
mission route
    ├─► behavior stack ──► /planning/scenario_planning/velocity_smoother/trajectory
    │                              │
    │                              ▼
    │                    ┌─────────────────────┐
    │                    │  planner_selector   │──► /planning/planner_selector/trajectory
    │                    │  (service switch)   │──► /planning/turn_indicators_cmd
    │                    └─────────────────────┘
    │                              ▲
    └─► diffusion stack ─► /planning/trajectory_generator/trajectory
```

Enable with `planning_setting:=dual_planner`. The planning validator then consumes `/planning/planner_selector/trajectory`.

## Interfaces

### Subscriptions

| Topic | Type | Description |
| --- | --- | --- |
| `~/input/behavior/trajectory` | `autoware_planning_msgs/msg/Trajectory` | Behavior (velocity smoother) output |
| `~/input/diffusion/trajectory` | `autoware_planning_msgs/msg/Trajectory` | Diffusion pipeline output |
| `~/input/behavior/turn_indicators` | `autoware_vehicle_msgs/msg/TurnIndicatorsCommand` | Behavior turn indicators |
| `~/input/diffusion/turn_indicators` | `autoware_vehicle_msgs/msg/TurnIndicatorsCommand` | Diffusion turn indicators |

### Publications

| Topic | Type | Description |
| --- | --- | --- |
| `~/output/trajectory` | `autoware_planning_msgs/msg/Trajectory` | Selected trajectory |
| `~/output/turn_indicators` | `autoware_vehicle_msgs/msg/TurnIndicatorsCommand` | Selected turn indicators |
| `~/output/selected_planner` | `std_msgs/msg/String` | Current planner (`behavior` / `diffusion`), latched |

### Services

| Service | Type | Description |
| --- | --- | --- |
| `~/select_planner` | `autoware_planner_selector/srv/SelectPlanner` | Switch planner (`behavior` or `diffusion`) |

FQN under the default launch namespace:

- Service: `/planning/planner_selector/select_planner`
- Selected planner topic: `/planning/planner_selector/output/selected_planner`

### SelectPlanner.srv

```text
string planner   # "behavior" | "diffusion"
---
bool success
string message
string current_planner
```

## Parameters

| Name | Type | Default | Description |
| --- | --- | --- | --- |
| `update_rate` | double | `10.0` | Timer rate for republishing the selected trajectory [Hz] |
| `default_planner` | string | `behavior` | Initial selection (`behavior` or `diffusion`) |
| `max_trajectory_age_sec` | double | `1.0` | Reject selected trajectory older than this [s] |

Config file: `config/planner_selector.param.yaml`.

## Launch

Included automatically when `planning_setting` is `dual_planner` (see `tier4_planning_launch` / `planning.launch.xml`).

Standalone:

```bash
ros2 launch autoware_planner_selector planner_selector.launch.xml
```

### Autoware dual mode

```bash
# Planning simulator (default may already be dual_planner in local trees)
ros2 launch autoware_launch planning_simulator.launch.xml planning_setting:=dual_planner

# Full stack
ros2 launch autoware_launch autoware.launch.xml planning_setting:=dual_planner
```

Allowed `planning_setting` values:

| Value | Behavior stack | Diffusion stack | Selector |
| --- | --- | --- | --- |
| `rule_based` | yes | no | no |
| `diffusion_planner` | no | yes | no |
| `dual_planner` | yes | yes | yes |

In dual mode, turn-indicator outputs from each stack are remapped to separate topics so they do not collide, then muxed by this node onto `/planning/turn_indicators_cmd`.

## Switching planners

### CLI

```bash
ros2 service call /planning/planner_selector/select_planner \
  autoware_planner_selector/srv/SelectPlanner "{planner: diffusion}"

ros2 service call /planning/planner_selector/select_planner \
  autoware_planner_selector/srv/SelectPlanner "{planner: behavior}"
```

### RViz panel

Package: `autoware_planner_selector_rviz_plugin`

1. Source the workspace (`install/setup.bash`).
2. In RViz: **Panels → Add New Panel → PlannerSelectorPanel**.
3. Use **Behavior** / **Diffusion** buttons when the status shows the service is ready.

The panel calls `/planning/planner_selector/select_planner` and displays `/planning/planner_selector/output/selected_planner`.

## Behavior notes

- Both stacks keep running; only the published trajectory / turn indicators change.
- If the selected planner has no fresh trajectory, a warning is logged and nothing is published for that cycle (`No trajectory available` / stale age).
- `~/output/selected_planner` is published on startup and whenever the selection changes (transient local).

## Troubleshooting

| Symptom | Likely cause | Action |
| --- | --- | --- |
| RViz panel stuck on “Waiting for service” | Not launched with `dual_planner`, or service name mismatch | Use `planning_setting:=dual_planner`; confirm `ros2 service list \| grep select_planner` shows `/planning/planner_selector/select_planner` |
| Switched to diffusion but no trajectory | Diffusion model / TensorRT engine failed to load | Check diffusion node logs for `Failed to setup TRT engine` or `incompatible device`; delete stale `*.engine` under `$(data_path)/diffusion_planner/` and restart so engines rebuild for the current GPU |
| Package not found at launch | Workspace not sourced after build | `source install/setup.bash` |

## Related packages

- `autoware_planner_selector_rviz_plugin` — RViz control panel
- `tier4_planning_launch` — `dual_planner` wiring in `planning.launch.xml`
- `autoware_diffusion_planner` — diffusion trajectory source
- Behavior path / scenario / velocity smoother — behavior trajectory source
