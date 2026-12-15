# carla_v0_10_0_kiapi_ioniq5_sensor_kit_launch

Sensor kit for **CARLA 1.0.0** (UE5) with the ego vehicle **`vehicle.kiapi.ioniq5`**, driven through `carla_simple_bridge` (`kiapi_carla_bridge`), which publishes the ego vehicle sensors under `/carla/ego_vehicle`.
The sensor poses match `config/010/ioniq5/wired.yaml` (including PAI surround cameras in the TF tree). Autoware sensing remaps the main sensors (top lidar, `rgb_front`, IMU, GNSS); other camera topics stay under `/carla/ego_vehicle/*`.

- `carla_v0_10_0_kiapi_ioniq5_sensor_kit_description`: sensor TF tree (URDF) and calibration
- `carla_v0_10_0_kiapi_ioniq5_sensor_kit_launch`: `sensing.launch.xml` connecting the bridge topics to Autoware `/sensing/*`

Use it with `sensor_model:=carla_v0_10_0_kiapi_ioniq5_sensor_kit` (see `autoware_launch/launch/KIAPI_carla.launch.xml`).
The calibration is read from `individual_params/config/<vehicle_id>/carla_v0_10_0_kiapi_ioniq5_sensor_kit/` (same values as the description package), together with `imu_corrector.param.yaml`.

## Bridge sensors (kiapi_carla_bridge `config/010/ioniq5/{wifi,wired}.yaml`)

Calibration matches **`config/010/ioniq5/wired.yaml`**.

| name        | type                    | spawn_point (wired)                         | wifi                                                       | wired                                                       |
| ----------- | ----------------------- | ------------------------------------------- | ---------------------------------------------------------- | ----------------------------------------------------------- |
| `rgb_front` | `sensor.camera.rgb`     | `[0.416, 0.0, 1.65, 0.0, 0.0, 0.0]`         | 320x180, fov 74.5, sensor_tick 0.1 (older mount)           | 1280x720, fov 74.5, sensor_tick 0.1                         |
| `lidar`     | `sensor.lidar.ray_cast` | `[-0.284, 0.0, 2.095, 0.27, -1.05, 0.0]`    | range 200, 128 ch angles, 1120000 points/s, 20 Hz          | range 200, 128 ch angles, 4390000 points/s, 20 Hz           |
| `imu`       | `sensor.other.imu`      | `[-1.484, 0.0, 0.8, 0.0, 0.0, 89.0]`        |                                                            |                                                             |
| `gnss`      | `sensor.other.gnss`     | `[-1.484, 0.0, 0.0, 0.0, 0.0, 0.0]`         |                                                            |                                                             |

PAI surround cameras are in the URDF/TF (`rgb_*_link` / `rgb_*_link_optical`) and are relayed to `/sensing/camera/<name>/` (see Topic mapping).

The LiDAR `rotation_frequency` must be `1 / fixed_delta_seconds` (20) for a full 360 deg scan per measurement.
The lidar spawn point is the measurement frame `velodyne_top` (`velodyne_top_base_link` + 0.06611 m of the VLS-128 xacro).

Select the matching converter parameters with `carla_network:=wired` (default, `010/ioniq5/wired.yaml`) or `carla_network:=wifi`.

## Topic mapping

| carla_simple_bridge                        | Processing                                                     | Autoware                                                    |
| ------------------------------------------ | -------------------------------------------------------------- | ----------------------------------------------------------- |
| `/carla/ego_vehicle/lidar`                 | `carla_pointcloud_converter` (XYZI -> XYZIRC, `velodyne_top`)  | `/sensing/lidar/top/pointcloud_before_sync`                 |
|                                            | self / mirror crop box, relay                                  | `/sensing/lidar/concatenated/pointcloud`                    |
| `/carla/ego_vehicle/imu`                   | `carla_sensor_relay` (`imu_link`), `imu_corrector`             | `/sensing/imu/carla/imu_raw`, `/sensing/imu/imu_data`       |
| `/carla/ego_vehicle/gnss`                  | `carla_sensor_relay` (`gps_link`), `gnss_poser` (only with `launch_gnss:=true`) | `/sensing/gnss/pose_with_covariance`       |
| `/carla/ego_vehicle/rgb_front/image/compressed` | `carla_sensor_relay` (`camera_optical_link`)              | `/sensing/camera/traffic_light/image_raw/compressed`        |
| `/carla/ego_vehicle/rgb_front/camera_info` | `carla_sensor_relay` (`camera_optical_link`)                   | `/sensing/camera/traffic_light/camera_info`                 |
| `/carla/ego_vehicle/rgb_cross_left/{image/compressed,camera_info}`, `rgb_front_wide`, `rgb_cross_right`, `rgb_rear_left`, `rgb_rear_right`, `rgb_front_tele` | `carla_sensor_relay` (`camera_names`, frame `<name>_link_optical`) | `/sensing/camera/<name>/image_raw/compressed`, `/sensing/camera/<name>/camera_info` |
| `/vehicle/status/velocity_status`          | `vehicle_velocity_converter`                                   | `/sensing/vehicle_velocity_converter/twist_with_covariance` |

GNSS is disabled because the bridge cannot parse the KIAPI georeference (`+proj=utm +zone=52 ...`) and falls back to default latitude/longitude, which does not match the map projector of `kiapi_260107_carla`.

## Frames

`carla_simple_bridge` publishes its own sensor frames on `/tf_static` (`ego_vehicle -> ego_vehicle/lidar`, ...).
The sensor kit uses the link names of the real vehicle and the converter / relay nodes rewrite the `frame_id` of every message:

```text
base_link
└── sensor_kit_base_link
    ├── velodyne_top_base_link        (1.2, 0, 2.02889, roll 0.27 deg, pitch 1.05 deg)
    │   └── velodyne_top              (+0.06611, ego_vehicle/lidar)
    ├── camera_link                   (1.9, 0, 1.65)          # rgb_front
    │   └── camera_optical_link
    ├── rgb_cross_left_link           # PAI cross left 120fov
    │   └── rgb_cross_left_link_optical
    ├── rgb_front_wide_link           # PAI front wide 120fov
    │   └── rgb_front_wide_link_optical
    ├── rgb_cross_right_link          # PAI cross right 120fov
    │   └── rgb_cross_right_link_optical
    ├── rgb_rear_left_link            # PAI rear left 70fov
    │   └── rgb_rear_left_link_optical
    ├── rgb_rear_right_link           # PAI rear right 70fov
    │   └── rgb_rear_right_link_optical
    ├── rgb_front_tele_link           # PAI front tele 30fov
    │   └── rgb_front_tele_link_optical
    ├── imu_link                      (0, 0, 0.8, yaw -89 deg)
    └── gps_link                      (0, 0, 0)
```

## Tuning points

- `carla_v0_10_0_kiapi_ioniq5_sensor_kit_description/config/sensor_kit_calibration.yaml`: sensor poses. Convert to the bridge `spawn_point` (CARLA actor origin, y right, degrees) with `x - 1.484`, `-y`, `z`, `roll`, `-pitch`, `-yaw`. `-1.484` is the measured `ego_vehicle` origin to rear axle offset of `vehicle.kiapi.ioniq5`, see `carla_v0_10_0_kiapi_ioniq5_vehicle_launch/README.md`.
- `carla_v0_10_0_kiapi_ioniq5_sensor_kit_launch/config/carla_pointcloud_converter_<carla_network>.param.yaml`: `channels`, `upper_fov`, `lower_fov` must match the bridge lidar `channel_angles` span; they are used to compute the `channel` (ring) field.
- `carla_v0_10_0_kiapi_ioniq5_sensor_kit_launch/config/carla_sensor_relay.param.yaml`: frame names used for IMU / GNSS / camera.
