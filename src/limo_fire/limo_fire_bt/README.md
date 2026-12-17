# limo_fire_bt — 임무 행동 트리

순찰 → 불·연기 발견 → 신고 → 고급 모드(연기·물·탐사) → 실패하면 베이직 복귀. 트리는 `behavior_trees/limo_fire_bt.xml`(BehaviorTree.CPP 4.x),
노드는 이 패키지의 C++ 이고 실행 파일 `mission` 이 트리를 돌린다. 주행은 Nav2 `navigate_to_pose` 액션을 부른다(Nav2 bt_navigator 와 따로). 순찰만은 설정 `patrol_nav_action`(launch 인자 `nav_action`)으로 탐사 스택의 `/explore/navigate_to_pose`(같은 NavigateToPose — limo_fire_explore README "주행 목표 서버")를 쓸 수 있다. 불 대응·연기 속 수색은 늘 Nav2.
시뮬 확인 순서는 [docs/bt_sim_plan.md](../../../docs/bt_sim_plan.md).

```bash
# 실물 (순찰점 파일은 아직 없음)
ros2 launch limo_fire_bt bt.launch.xml patrol_file:=<순찰점 yaml>
# Webots: 시뮬·Nav2·운용 화면·임무 BT 를 한 번에 (순찰점은 월드 yaml)
ros2 launch limo_fire_bringup sim.launch.xml world:=limo_fire_maze slam:=false bt:=true   # 순찰점이 저장 지도 좌표
# 또는 시뮬을 먼저 띄운 뒤 임무만
ros2 launch limo_fire_bt bt.launch.xml sim:=true patrol_file:=$HOME/limo_fire_ws/sim/webots/worlds/limo_fire_maze.yaml
ros2 topic echo /mission/events                      # 관리자 알림 (JSON 한 줄)
ros2 service call /mission/request_survivor_search std_srvs/srv/SetBool "{data: true}"   # 탐사 모드 요청
```

Groot2 Monitor 는 `localhost:1667`(설정 `groot_port`). `btlog_dir:=<폴더>` 면 판마다 `.btlog` 를 남겨 Groot2 로 다시 본다.

운용 화면(통합 뷰어 `limo_fire_viewer`)의 임무 흐름 띠·현황판(`/mission/overlay`)에 지금 모드·단계(실행 중인 서브트리)·실행 중인 노드·순찰점·사건·실패 사유·최근 알림 3 개가 뜬다. 0.5 초마다 갱신하고, 크기·줄 수는 설정 `overlay.*`.

## 구조

| 파일 | 무엇 |
|---|---|
| `src/mission_node.cpp` | 설정 읽기 → 트리 만들기 → `tick_hz` 로 틱. 멈출 때 진행 중 노드를 멈춰 Nav2 목표·펌프·연기 모드·탐사를 끈다. `mission --model` 은 `<TreeNodesModel>` 을 코드에서 뽑아 낸다 |
| `src/ros_context.cpp` | 노드끼리 나눠 쓰는 ROS 연결: 토픽 구독(처음 쓸 때 만들어 공유), 토픽 주기, 탐지 기록, 물체 목록, 로봇 위치(TF), 사건 기록, 알림 |
| `src/status_overlay.cpp` | RViz 임무 현황판: 트리에서 실행 중인 서브트리·노드와 블랙보드 값을 읽어 `OverlayText` 로 냄 (트리는 바꾸지 않음) |
| `src/ros_helpers.cpp` | Nav2 목표·`SetBool` 서비스 호출을 틱마다 상태만 보게 감싼 것. 서버가 `server_timeout_s` 안에 없으면 실패 |
| `src/condition_nodes.cpp` | `IsTopicAlive` `IsAutoMode` `IsFireDetected` `IsSmokeDetected` `IsFireGone` `IsLocalizationStable` `IsSameIncident` `IsServiceAvailable` `IsSmallFire` `IsSurvivorSearchRequested` `IsTemperatureDropped` `IsWithinTimeLimit` `HasUnexploredFrontier` `IsDepthAlignedToColor` |
| `src/motion_nodes.cpp` | `LoadPatrolRoute` `GetNextWaypoint` `NavigateToWaypoint` `LogPatrolIssue` `StopRobot` `LookAtHazard`(멈춘 채 불을 다시 보고, 안 보이면 그쪽으로 돌거나 한 바퀴 돌며 찾기) `StepTowardHazard`(거리를 못 잰 불 쪽으로 조금 다가가기) `MonitorFromSafeDistance` `SearchSmokeZone` `ExploreFrontiers` |
| `src/mission_nodes.cpp` | `CreateIncident` `NotifyAdmin` `Call119` `RecordFireLocation` `StartMissionTimer` |
| `src/hardware_nodes.cpp` | `SprayWater` `StopPump`(물 모드 때 것 — 트리에서 안 씀) |
| `src/launcher_nodes.cpp` | 발사대 모드: `ApproachAimAndShoot`(조준 노드 `/launcher/approach_aim` 의 `~/start` 를 부르고 `~/state` 가 `shot_done` 이면 SUCCESS, 다른 끝·거절·시간 초과는 FAILURE, 멈추면 `~/cancel`) · `WaitForReload`(사람이 공을 넣고 `ros2 topic pub --once /launcher/reloaded std_msgs/msg/Empty`). 시험 `test/test_launcher_nodes.cpp`(가짜 조준 노드) |
| `config/limo_fire_bt.yaml` | 실물 설정. 시뮬은 위에 `limo_fire_bt_sim.yaml` (토픽 바꿔 읽기·주기 문턱·리모컨 검사 끔) |

## 노드가 기대는 것

| 무엇 | 어디서 | 상태 |
|---|---|---|
| 센서 주기 | 트리의 `IsTopicAlive` (타입 상관없이 받음). 시뮬 차이는 `topic_remap`·`min_hz_override` | 있음 |
| 불·연기·사람 탐지 | `/perception/detections` (시뮬은 `/gt/detections`), `hit_window_s` 안에 `min_hits` 장 | 있음 |
| 불 위치·크기·사람 수 | `/perception/objects` (`use_depth` 일 때). 없으면 정렬된 깊이 영상에서 탐지 상자 가운데 거리(`depth.*`), 깊이도 없으면 카메라 앞 `approx_distance_m`(잠정) | 있음 |
| 순찰점 | `patrol_file` yaml `patrol: [[x, y], ...]`. `robot_start` 가 있으면 세계 좌표(시뮬 월드 yaml)로 보고 지도로 옮김 | 시뮬만 |
| 연기 모드·사람 수색 | `/smoke_mode/set`, `/smoke_search/set`·`state`·`status`·`people` (limo_fire_navigation "연기 속 수색"). 끝나면 `SMOKE_SEARCH_END` 알림. 시험 `test/test_smoke_search_node.cpp`(가짜 노드) | 있음 (실물 시험 전) |
| 탐사 | `/explore/enable`·`/explore/state` (limo_fire_explore 합친 탐사) | 있음 |
| 관리자 알림 | `/mission/events` 에 냄. 웹 앱(limo_fire_report)이 119 신고·화재 감지를 현장 기록에 보임 | 내기만 |
| 119 신고 | 로그와 `/mission/events` 에만 남김 | 중계 없음 |
| 스피커 | 카메라로 본 **불이 물체 지도에 올라가 있으면** 사건당 한 번 (지도에 없는 한두 장 오탐으로는 안 울림 — 아직 없으면 같은 불을 다시 볼 때) `AnnounceEvacuation` 이 `/speaker/evacuation`(esp32_bridge)을 켜고 16 s 뒤(안내 두 번 15.7 s) 끈다. 기다리지 않아 불 대응은 그대로 이어지고, 연기만 본 사건은 나중에 불이 보일 때 튼다. 연기 속에서는 `smoke_search` 가 열화상으로 불을 찾았을 때. 시험 `test/test_announce_fire.cpp`(가짜 스피커) | 있음 (실물 시험 전) |
| 펌프·열화상 | `/pump/set`, `/thermal/image_raw` — 이름·타입 잠정 | 부품 대기 |
| 사람 수 | 연기 모드에서 `smoke_search` 가 경유지마다 멈춰 레이더(`/radar/targets`)로 센 사람 수(`/smoke_search/people`). 레이더가 안 들어오면 열화상으로 센 가까운 사람 | 실물 시험 전 |

부품이 없으면 그 고급 모드는 진입 조건에서 걸러진다. 연기 모드는 스피커가 없어도 끝나지 않는다 — 수색 노드가 경고만 하고 방송 없이 수색한다(2026-12-15, 전엔 수색 내내 방송하고 스피커가 없으면 `SPEAKER_FAULT`).

## 확인한 것 (2026-11-11, Jazzy, Nav2·시뮬 없이 가짜 센서)

- 센서가 없으면 `SENSOR_FAULT` 알림 후 5 초마다 다시 점검. 다 들어오면 순찰 시작, Nav2 가 없으면 순찰점마다 `PATROL_POINT_SKIPPED`.
- 불 탐지를 켜면 순찰 멈춤 → 사건 1 → `HAZARD_DETECTED` 한 번, 119 는 막힘 로그 → 고급 모드 없음 → `FALLBACK_TO_BASIC` → 다시 봐도 같은 사건(신고 되풀이 없음).
- 라이다를 끊으면 `SENSOR_FAULT` `LIDAR_TOPIC_LOST`.
- 로봇 Jetson(Humble)에 BehaviorTree.CPP 4.x 가 있는지 아직 확인 안 함 (Humble apt 는 4.6.x 로 알려짐 — 이 코드는 4.10 에서만 빌드해 봄).

## 시뮬에서 확인한 것 (2026-11-13~14, Jazzy PC, Webots `limo_fire_maze` + Nav2, YOLO 대신 정답 카메라)

- 순찰점을 따라 돌고, 불을 보면 순찰 멈춤 → 새 사건 → 신고 한 번 → 고를 고급 모드 없음 → 베이직 복귀(안전거리 감시 60 s) → 순찰 재개 (S2).
- 같은 불을 다시 보면 같은 사건으로 판별, 신고를 되풀이하지 않고 처리 뒤 300 s 동안 순찰을 멈추지 않음 (S3, 아래 "이미 처리한 불").
- 불 위치는 물체 지도가 없는 PC(CUDA 없음)라 깊이 영상으로 잰다. 시뮬 불·연기는 반투명 그림판이라 깊이를 자주 못 읽어 2 m 로 대신하는 일이 많고, 그때 같은 불이 사건 둘로 갈리기도 한다. 실물(깊이 정렬 + 물체 지도)에서 다시 볼 것.
- 시작 직후 라이다 점검이 한 번 실패(`LIDAR_TOPIC_LOST`)하고 5 s 뒤 통과 — 2 s 창을 채우기 전에 잰다. 고칠 것.

## 이미 처리한 불

순찰 중 불을 보면 멈추는데, 이미 처리한 사건 자리(3 m 안)의 불은 처리(`MarkIncidentHandled`) 뒤 `recheck_s`(300 s) 동안 멈추지 않고 순찰을 계속한다(`IsKnownHazard`). 300 s 가 지나도 보이면 다시 멈춰 감시한다. 이것이 없으면 꺼지지 않은 불 앞에서 감시 → 순찰 시작 → 같은 불 → 감시만 되풀이한다.
