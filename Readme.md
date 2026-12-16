# KIAPI Planning Workspace (Autoware v0.52)

KIAPI Ioniq5용 Autoware Humble / universe **v0.52** 워크스페이스입니다.  
Docker 이미지 `kiapi/autoware-alpamayo`로 Autoware + [Alpamayo](https://github.com/BottleXu/alpamayo-autoware)(1.5 / Super / Edge)를 다른 워크스테이션에서도 동일하게 실행할 수 있습니다.

## Docker (권장)

이미지는 ROS 2 Humble + CUDA + Alpamayo Python venv만 포함합니다.  
`KIAPI_Planning_ws`와 `alpamayo-autoware`는 모두 **호스트에서 마운트**합니다 (venv는 `/opt/alpamayo/venvs`).  
모델 가중치는 Hugging Face 캐시 / `models` 볼륨에 둡니다.

| | 크기 (대략) |
|--|--|
| `kiapi/autoware-alpamayo:latest` | ~39 GB |
| 이전 `humble/autoware:261208` | ~85 GB |

상세: [docker/README.md](docker/README.md)

### 빌드

```bash
cd /path/to/KIAPI_Planning_ws

# 로컬 alpamayo-autoware (빌드 시 venv 의존성 설치용)
./docker/build.sh

# 또는 GitHub
ALPAMAYO_CONTEXT=https://github.com/BottleXu/alpamayo-autoware.git ./docker/build.sh
```

### 실행 (Compose)

```bash
./docker/docker-run.sh          # X11 준비 + docker compose run
./docker/local_dev_run.sh       # + Cursor plans 마운트

# 다른 워크스테이션 — env 또는 docker/.env.example → .env
KIAPI_WS=/data/KIAPI_Planning_ws ALPAMAYO_HOST_DIR=/data/alpamayo-autoware HF_CACHE=/data/huggingface MAP_DIR=/data/maps AUTOWARE_DATA=/data/autoware_data ./docker/docker-run.sh
```

컨테이너 안에서:

```bash
source /root/KIAPI_Planning_ws/install/setup.bash
cd "$ALPAMAYO_ROOT"

# Alpamayo 2 Edge
VENV=$A2E_VENV ./run_alpamayo2_edge_node.sh

# Alpamayo 1.5 / 2 Super
./run_alpamayo2_node.sh
```

`install/`이 다른 이미지(`humble/autoware:261208` 등)에서 빌드된 경우 바이너리 로드가 실패할 수 있습니다. 그때는 컨테이너에서 한 번 다시 빌드합니다:

```bash
cd /root/KIAPI_Planning_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
```

### GPU VRAM

- Edge: 16 GB+ 권장 (~6 GB peak)
- 1.5: 24 GB+ 권장
- Super: 80 GB+ (peak ~69 GB)

---

# KIAPI_ioniq5_1.0.8 v0.52 In-place 마이그레이션 (planning 우선)

## C. 대상 패키지 목록 (교체 후 KIAPI 경로, `src/` 기준)

이 목록은 KIAPI 커스텀을 이식할 대상입니다. 0.41.2 대비 KIAPI planning diff 전체(universe 24개 파일, autoware_launch planning 10개 파일과 launch 1개, rough_goal_publisher)와 대조했습니다. v0.52에서 업데이트되거나 새로 생긴 패키지는 교체할 때 자동으로 들어오며, D에서 다룹니다.
- 코드 패치:
  - `core/autoware_core/planning/autoware_velocity_smoother`
  - `universe/autoware_universe/planning/behavior_velocity_planner/autoware_behavior_velocity_traffic_light_module`
- 파라미터/launch: `launcher/autoware_launch/autoware_launch/`의 다음 파일
  - `config/planning/preset/default_preset.yaml`
  - `config/planning/scenario_planning/common/common.param.yaml`
  - `config/planning/scenario_planning/common/autoware_velocity_smoother/{velocity_smoother,Analytical}.param.yaml`
  - `config/planning/scenario_planning/lane_driving/behavior_planning/behavior_path_planner/behavior_path_planner.param.yaml`
  - `.../behavior_path_planner/autoware_behavior_path_dynamic_obstacle_avoidance_module/dynamic_obstacle_avoidance.param.yaml`
  - `.../behavior_path_planner/avoidance_by_lane_change/avoidance_by_lane_change.param.yaml`
  - `.../behavior_velocity_planner/behavior_velocity_planner_common.param.yaml`
  - `.../motion_planning/motion_velocity_planner/{obstacle_stop,obstacle_cruise,obstacle_slow_down}.param.yaml`
  - `launch/components/tier4_planning_component.launch.xml`
  - `launch/KIAPI.launch.xml`, `launch/autoware.launch.xml`
- 기타 파라미터/launch:
  - `launcher/autoware_launch/tier4_universe_launch/tier4_planning_launch/launch/scenario_planning/scenario_planning.launch.xml`(`publish_debug_trajs`, 선택)
- 그대로 복사(`ros2 run`으로 따로 실행): `rough_goal_publisher`(rclpy), `waypoint_to_trajectory`, `platoon_waypoint_poser`, `kiapi_waypoints_msgs`
  - `platoon_waypoint_poser`의 `autoware_geography_utils`는 core로 옮겨졌지만 `project_forward()` API는 같습니다.
- 인터페이스만 확인(다시 빌드): `control_cmd_converter`, `static_traffic_light_pub`, `spat_receiver`
- 이식하지 않음:
  - `obstacle_cruise_planner`/`obstacle_stop_planner`(v0.52에서 제거됨)
  - `vehicle_info_utils` 기본값 덮어쓰기(sample_vehicle_description으로 대체)
  - `kiapi_vehicle_launch`(제원이 다르고 참조하는 곳이 없음)
  - rviz plugin 아이콘
  - velocity_smoother launch 기본값 `Analytical`(preset의 JerkFiltered가 우선함)
  - `external_velocity_limit_selector` 패키지 config(100/100/3): 런타임에 로드되지 않습니다. v0.52 selector는 `common.param`의 `max_vel`(27.7)을 씁니다.
  - `velocity_smoother.param.yaml`의 `max_velocity` 27.7: v0.52 selector와 smoother 모두 이 키를 읽지 않습니다.
  - `tier4_planning_launch/planning.launch.xml`: 주석만 바뀌었습니다.
  - `traffic_light` 패키지 config 0.5/0.5: 0.41에서도 적용되지 않았습니다. 실제 값 0.0/1.0을 유지하며, 이는 v0.52 기본값과 같습니다.
  - universe 패키지 config 중 런타임에 autoware_launch 값으로 덮이는 것: velocity_smoother, BPP, BVP common, obstacle_cruise_planner `default_common`
- 런타임 값과 다르게 적용하는 항목(사용자 결정):
  - motion_velocity_planner obstacle 모듈: KIAPI `obstacle_stop_planner` 값(35 / ACC 30)을 참고해 올립니다. 0.41에서는 실행되지 않던 값입니다.

## D. v0.52 신규/업데이트 패키지 처리
planning 패키지(universe planning, core planning, tier4_planning_launch) 기준으로 KIAPI는 58개(커스텀 제외), v0.52 태그 원본은 81개입니다.
- 공통 52개: v0.52 버전으로 업데이트됩니다(코드 패치 2개 제외하면 그대로 사용).
- KIAPI에만 있고 v0.52에서 삭제되거나 이름이 바뀐 6개:
  - `autoware_behavior_velocity_run_out_module`은 `autoware_motion_velocity_run_out_module`로 바뀌었습니다.
  - `autoware_motion_velocity_planner_common_universe`, `autoware_motion_velocity_planner_node_universe`는 `autoware_motion_velocity_planner_common`, `autoware_motion_velocity_planner`로 바뀌었습니다.
  - `autoware_obstacle_cruise_planner`, `autoware_obstacle_stop_planner`는 제거되었습니다(MVP obstacle 모듈로 대체).
  - `autoware_planning_test_manager`는 `core/autoware_core/testing`으로 옮겨졌습니다.
- v0.52 신규 29개. `autoware_planner_selector`는 v0.52 태그에 없는 사용자 추가 패키지이므로 여기서 세지 않고 E에서 따로 이식합니다:
- 기본으로 실행되어 검증이 필요한 패키지:
  - motion_velocity_planner 계열(`obstacle_stop`/`slow_down`/`cruise`): 필수
  - `run_out`(behavior에서 motion으로 이동)
  - `boundary_departure_prevention`, `road_user_stop`
  - `bidirectional_traffic`
  - planning_validator의 `latency`/`trajectory`/`intersection_collision`/`rear_collision` checker
  - `hazard_lights_selector`, `manual_lane_change_handler`, core의 `mission_planner`
- 기본으로 꺼져 있어 빌드만 되는 패키지:
  - `direction_change`, `roundabout`
  - `diffusion_planner`, `trajectory_{adapter,concatenator,modifier,optimizer,ranker,selector,validator}`(`planning_setting=rule_based`에서는 실행되지 않음. `dual_planner`/`diffusion_planner` 설정에서는 E를 참고)
  - `path_generator`, `core_planning`, `planning_validator_test_utils`
- 방침:
  - 처음에는 v0.52 기본값을 그대로 둡니다. 검증에서 문제가 생긴 모듈만 preset에서 끄고 OVERRIDE 사유를 기록합니다.
  - 빌드 시간을 줄이려면 쓰지 않는 패키지를 `--packages-skip`으로 뺍니다(선택). 단, E의 dual planner를 쓰려면 `diffusion_planner`와 `trajectory_*`는 빼지 않습니다.

## E. dual planner (사용자 추가 작업, `/root/git/autoware`에서 이식)

`/root/git/autoware`에서 사용자가 한 dual path planner 작업입니다(`planning_setting:=dual_planner`). 파일 목록은 [MODIFIED_FILES.md](/root/git/autoware/src/universe/autoware_universe/planning/autoware_planner_selector/MODIFIED_FILES.md)에 있습니다. behavior planner와 diffusion planner를 함께 띄우고, selector 노드가 trajectory와 turn indicator를 골라 보냅니다(`SelectPlanner.srv`, rviz 패널 버튼).
- 신규 패키지(untracked, 그대로 복사):
  - `universe/autoware_universe/planning/autoware_planner_selector`: 의존성은 `autoware_agnocast_wrapper`, `autoware_planning_msgs`, `autoware_utils`, `autoware_vehicle_msgs`, `rclcpp_components`, `rosidl_default_generators`
  - `universe/autoware_universe/visualization/autoware_planner_selector_rviz_plugin`: `PlannerSelectorPanel`
- launch 연동 수정(태그 대비 `git diff`를 patch로 적용):
  - `tier4_universe_launch/tier4_planning_launch/`:
    - `launch/planning.launch.xml`: dual 플래그, 두 스택과 selector 실행, validator 입력 remap
    - `launch/scenario_planning/lane_driving/behavior_planning/behavior_planning.launch.xml`: `output_turn_indicators`
    - `launch/learning_based_planning/diffusion_planner.launch.xml`: `output_turn_indicators`, `launch_dummy_velocity_smoother`
    - `launch/scenario_planning/lane_driving.launch.xml`, `launch/scenario_planning/scenario_planning.launch.xml`: arg 전달
    - `package.xml`: `exec_depend autoware_planner_selector`
  - `autoware_launch/launch/`:
    - `autoware.launch.xml`, `planning_simulator.launch.xml`, `e2e_simulator.launch.xml`, `components/tier4_planning_component.launch.xml`: `planning_setting` 전달
    - `components/tier4_system_component.launch.xml`: dual_planner용 diagnostic graph 경로
- diffusion_planner NaN centerline 수정(patch 적용):
  - `universe/autoware_universe/planning/autoware_diffusion_planner/src/conversion/lanelet.cpp`: centerline이 NaN이면 좌우 경계의 중점으로 다시 만들고, 그래도 유효하지 않은 lanelet은 건너뜁니다.
  - `src/preprocessing/lane_segments.cpp`: non-finite 점을 검사합니다.
- rviz: `autoware.rviz`에 `PlannerSelectorPanel`만 추가합니다(사용자 diff의 Panels 항목과 Window Geometry 항목). 파일 전체를 덮어쓰지는 않습니다.
- lane_change 튜닝(`lane_change.param.yaml`, `# {OVERRIDE: KIAPI dual planner tuning}`):
  - `max_prepare_duration` 1.0, `min_prepare_duration` 0.2, `lateral_jerk` 1.3
  - `min_lane_changing_velocity` 1.94
  - lateral acc `min_values` `[0.6, 0.7, 0.8]`, `max_values` `[0.9, 1.0, 1.0]`
- 기본값: `planning_setting`은 모든 launch(`KIAPI.launch.xml`, `autoware.launch.xml`, `planning_simulator.launch.xml`)에서 `rule_based`입니다. dual planner는 `planning_setting:=dual_planner` arg로 선택합니다. 사용자 diff에서 `planning_simulator`의 기본값이 `dual_planner`였던 부분은 `rule_based`로 바꿉니다.
- 이식하지 않음:
  - 사용자 `common.param.yaml`의 `max_vel` 16.7(KIAPI 27.7을 씁니다)
  - `e2e_simulator.launch.xml`의 `map_path` 기본값(개인 경로)
  - 사용자 `sample_vehicle_description` 변경(내가 잘못 적용한 것이며, KIAPI `src/vehicle`을 씁니다)
- 참고: diffusion planner는 실행 시 모델 artifact(ONNX/TensorRT)가 필요합니다. `rule_based` 기본 실행에는 영향이 없습니다.
