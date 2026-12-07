# carla_v0_10_0_kiapi_ioniq5_vehicle_launch

Vehicle interface for **CARLA 0.10.0** (UE5) with the ego vehicle **`vehicle.kiapi.ioniq5`**, driven through `carla_simple_bridge` (`kiapi_carla_bridge`).
`vehicle_info.param.yaml` and `mirror.param.yaml` hold the dimensions of the real KIAPI ioniq5 (`KIAPI_ioniq5` `sample_vehicle_description`); only `max_steer_angle` is limited to what the CARLA vehicle can steer.

- `carla_v0_10_0_kiapi_ioniq5_vehicle_description`: `vehicle_info.param.yaml`, `mirror.param.yaml`, URDF and the IONIQ5 mesh
- `carla_v0_10_0_kiapi_ioniq5_vehicle_launch`: `vehicle_interface.launch.xml` converting between Autoware and `carla_msgs`

Requires `carla_msgs` from [ros-carla-msgs](https://github.com/carla-simulator/ros-carla-msgs) in the workspace.
## Topic mapping

| Autoware                                    | Node                           | carla_simple_bridge                        |
| ------------------------------------------- | ------------------------------ | ------------------------------------------ |
| `/control/command/control_cmd`              | `raw_vehicle_cmd_converter`    |                                            |
| `/control/command/actuation_cmd`            | `carla_vehicle_interface`      | `/carla/ego_vehicle/vehicle_control_cmd`   |
| `/control/command/gear_cmd`                 | `carla_vehicle_interface`      | `reverse` / `hand_brake` of the control    |
| `/vehicle/status/velocity_status`, `steering_status`, `gear_status`, `control_mode`, `turn_indicators_status`, `hazard_lights_status` | `carla_vehicle_interface` | `/carla/ego_vehicle/vehicle_status`, `/carla/ego_vehicle/odometry` |
| `/localization/kinematic_state`, TF `map -> base_link`, `/localization/initialization_state` | `carla_ground_truth_localizer` (ground truth mode only) | `/carla/ego_vehicle/odometry` |
| `/localization/acceleration`                | `twist2accel` (ground truth mode only) |                                    |

`carla_vehicle_interface` also serves `/control/control_mode_request`. In `MANUAL` mode it stops publishing `vehicle_control_cmd`, so another publisher such as `carla_simple_teleop` can drive the car.

## Run

```bash
# bridge (kiapi_carla_bridge workspace): config/010/wifi_ioniq5.yaml, town KIAPI, mode.publish.select direct
ros2 launch kiapi_carla_bridge kiapi_carla_bridge.launch.xml vehicle:=ioniq5

# Autoware (workspace root): ground truth localization (default), map kiapi_260107_carla
./run_carla.sh

# wired bridge config (wired_ioniq5.yaml: 128 ch lidar, 1920x1080 camera)
./run_carla.sh carla_network:=wired
```

`KIAPI_carla.launch.xml` turns off `static_motion_control_publisher` (`publish_control_mode` / `publish_motion_state`) and sets `is_simulation:=true`, which skips the real-vehicle CAN / QT nodes.

## vehicle.kiapi.ioniq5 measurements

Measured on the KIAPI town with `carla_vehicle_info_010` (length 4.678 m, width 2.171 m with mirrors, mass 1900 kg).
`wheel_base` (3.00 m) and `wheel_tread` (1.637 m) of the real vehicle are given with `--wheel-base` / `--wheel-tread`.

### Origin offset

`base_link` (rear axle center) is at `x = -1.484 m` from the CARLA actor origin (`ego_vehicle` TF of the bridge). This value is used by

- `carla_ground_truth_localizer.param.yaml`: `base_link_offset_x: -1.484`
- the bridge sensor `spawn_point`s (`x_carla = x_base_link - 1.484`), see `carla_v0_10_0_kiapi_ioniq5_sensor_kit_launch/README.md`

### Steering

The `steer` input is applied squared. The physics `max_steer_angle` (32 deg) and `steering_curve` reported by the Python API do not match the measurements.
Front wheel angles are equivalent angles computed from the turning radius with `wheel_base` 3.00 m.

| steer | 6.5 km/h | 11 km/h  | 16.5 km/h | 26 deg x steer² |
| ----- | -------- | -------- | --------- | --------------- |
| 0.25  | 1.6 deg  |          |           | 1.6 deg         |
| 0.35  |          |          | 2.9 deg   | 3.2 deg         |
| 0.5   | 6.4 deg  | 6.1 deg  | 5.9 deg   | 6.5 deg         |
| 0.75  | 14.5 deg | 14.0 deg |           | 14.6 deg        |
| 1.0   | 27.0 deg | 26.0 deg |           | 26.0 deg        |

`carla_vehicle_interface` uses `delta = 26 deg * ratio(speed) * steer^2` with `ratio` 1.0 up to 7 km/h, 0.96 at 11 km/h and 0.91 from 16.5 km/h (mild understeer).
`vehicle_info.param.yaml` `max_steer_angle` is 0.454 rad (26 deg, the real vehicle has 0.7 rad) so that Autoware never requests more than `steer = 1.0` can deliver.

### Accel / brake maps

`accel_map.csv` and `brake_map.csv` were measured with `carla_accel_map_010` (throttle 0.0 - 1.0, brake 0.0 - 0.7, 0 - 13.89 m/s; above 13.89 m/s the last column is used).

- The ioniq5 does not move from standstill below throttle 0.42 (0.40: 0.007 m/s², 0.42: 0.25 m/s², 0.46: 0.40 m/s², 0.50: 0.47 m/s²).
- The acceleration drops at 6.94 m/s (throttle <= 0.4) and at 12.5 - 13.89 m/s (throttle >= 0.5), probably gear shifts.
- Only throttle 1.0 gives at least 1.8 m/s² at every speed (0 m/s: 1.83 m/s²), so `max_throttle: 1.0`.
- Braking is linear, about -0.85 m/s² per 0.1 brake. Brake 0.8 is left out (`max_brake: 0.7`, -6.0 m/s²): its measurement scattered between -6.7 and -15 m/s².

## Tuning points

- `carla_v0_10_0_kiapi_ioniq5_vehicle_launch/config/carla_vehicle_interface.param.yaml`
  - `steer_sign`: flip if the car steers the opposite way.
  - `max_wheel_angle_deg`, `steer_exponent`, `steering_curve_*`: steering model above.
- `carla_v0_10_0_kiapi_ioniq5_vehicle_launch/config/carla_ground_truth_localizer.param.yaml`: `base_link_offset_x`.
- `carla_v0_10_0_kiapi_ioniq5_vehicle_launch/config/raw_vehicle_cmd_converter.param.yaml`: `max_throttle`, `max_brake`, `steer_pid`.
