# limo_fire_explore — 탐사 노드 (합친 탐사)

탐사 노드는 하나다: `explorer`(`/explore/explorer`, `app.launch.xml`). 위층이 고른 목표까지 아래층 A* 경로 추종이 바로 `/cmd_vel` 을 낸다 — Nav2 는 쓰지 않는다.
`/explore/enable`(std_srvs/SetBool)로 켜고 끄며, 운용 화면 통합 뷰어([limo_fire_viewer](../limo_fire_viewer/README.md))의
**🗺 탐사 → ▶ 탐사 시작 / ■ 탐사 멈춤** 단추가 이 서비스를 부른다. 실물에서 화면을 켜는 법은
[limo_fire_bringup README "실물에서 운용 화면 켜기"](../limo_fire_bringup/README.md#실물에서-운용-화면-켜기).

| 노드 | 무엇 | 켜기 |
|---|---|---|
| `explorer` | 위층 규칙(프론티어 후보 0 번) + 아래층 A* 경로 추종 (아래 "합친 탐사") — 시뮬과 같은 코드 | 멈춘 채 뜸 → 버튼 (리모컨 오토일 때만) |

탐사 강화학습(RL 정책 노드 `explore_rl`, 아래층 RL 정책 `lower:=rl`)은 2026-11-16 에 그만두고 [archive/rl](https://github.com/juyoung020/limo_fire_ws/tree/bd741233/archive/rl/README.md) 로 옮겼다
(실물에서 시뮬과의 격차가 컸고, A* 경로 추종 아래층이 훨씬 빠르고 잘 됐다). 그때의 이 README 는 `archive/rl/src/limo_fire/limo_fire_explore/README.md`.
패키지·노드 이름(`limo_fire_explore`, `explorer`)은 launch·녹화·RViz 설정이 쓰고 있어 그대로 둔다.

옛 구성: Nav2 `NavigateToPose` 로 프론티어 목표를 보내던 노드(`/explore/frontier_explorer`)는 2026-11-20 에 지웠다 — 탐사가 두 벌이 되지 않게.
그 코드·확인 기록(시뮬 2026-11-11, 실물 2026-11-18: Nav2 명령 0.26 m/s 에 바퀴 0.118 m/s, 라이다 한 평면이라 의자 좌판을 못 봄)은 커밋 `ae62588` 의 이 README.
시뮬 견줌 기준선(프론티어)은 `train/explore/baselines/frontier` 에 그대로 있다 — 로봇에서는 안 쓴다.

## 주행 목표 서버 (`/explore/navigate_to_pose`, 2026-11-20)

탐사 노드가 Nav2 와 같은 **`nav2_msgs/NavigateToPose` 액션**을 낸다. 목표 하나를 받으면 위층(탐사)은 쉬고 아래층
(A* + 지역 계획기 + 깊이 카메라 층 + 닿음 감지 + 막힘 복구 — 탐사와 같은 코드)이 그 자리까지 간다. 순찰을 이것으로 몰면 회피·경로 계획이 탐사와 한 벌이 된다.

```bash
# 실물: 탐사 노드는 늘 떠 있음 — 순찰(임무 BT 순찰 · click_patrol)만 이 서버로
ros2 launch limo_fire_bringup real.launch.xml bt:=true nav_action:=/explore/navigate_to_pose
# 시뮬
ros2 launch limo_fire_bringup sim.launch.xml world:=limo_fire_obstacles slam:=false bt:=true explore:=true nav_action:=/explore/navigate_to_pose
# 손으로 한 점
ros2 action send_goal /explore/navigate_to_pose nav2_msgs/action/NavigateToPose "{pose: {header: {frame_id: map}, pose: {position: {x: 1.0, y: 0.5}, orientation: {w: 1.0}}}}"
```

- **기본은 Nav2 그대로** (`nav_action:=/navigate_to_pose`). 불 대응·연기 구역 훑기는 늘 Nav2 — 연기 모드가 Nav2 장애물 지도·속도 한도에 기댄다.
- 받는 것: 목표 틀은 `map` 만 (아니면 거절). dry run · 리모컨 오토 아님(require_rc) 이면 거절. 다른 목표가 오면 앞 목표는 못 감(abort)으로 끝내고 새 목표.
- 상태 `/explore/state` 가 `navigating` (끝나면 `idle`) — 임무 BT 는 `running` 만 "밖에서 탐사를 켬" 으로 보므로 순찰이 꺼지지 않는다.
- 끝: 목표 0.25 m 안(또는 목표 칸이 막혀 경로가 앞에서 끝나면 0.5 m 안 — 계획기가 받아들이는 먼 허용도 주행 목표 동안 같은 0.5 m)에 들어오면 **받아들이는 띠**:
  바로 서지 않고 감속하며 더 다가가다가 0.05 m 안 · 경로 끝 · 1 s 동안 1 cm 더 못 가까워짐 중 하나면 목표 방향 0.25 rad 로 돌아 성공
  (`nav_arrive_m` · `nav_arrive_far_m` · `nav_reach_m` · `nav_band_s` · `nav_band_gain_m` · `nav_yaw_tol` — 구석·막다른 칸에서 허용 반경 끝에 서던 것).
  못 감 → 15 s 동안 0.5 m 못 움직임(`nav_progress_*`, Nav2 진척 검사 꼴) · 경로 없음 5 s · 아래층 막힘 복구(다시 계획 · 회전)를 다 쓰고 포기 · 닿음 · 리모컨 · 끔.
  탐사 버튼을 누르면 목표는 못 감으로 끝나고 탐사가 켜짐.
- 저장 지도: `/map`(map_server 또는 Cartographer)을 로봇 지도의 **아직 모르는 칸에만** 채운 뒤 계획 — 본 칸은 라이다 값이 먼저. 지도 창(25.6 m, 판 시작 자리 가운데) 밖 목표는 거절.
- 초음파(`/ultrasonic/front_left|front_right`): 1.0 m 안 메아리를 깊이 열 점(지역 계획기 거리 장·충돌 감시가 같이 쓰는 점)에 덧붙임. 원뿔(15°)이 넓어
  메아리 자리를 축에 찍으면 옆 틈(문)을 가짜로 막으므로 **라이다가 원뿔 안 그 거리 앞에서 이미 본 메아리는 뺀다**(`sonar_skip_lidar_seen`) — 라이다 높이 아래 물체·유리만 초음파 점이 됨.
- 막힘 처리 (2 차, 2026-11-20): 아래층 결정이 끝나 쉬면 같은 목표로 다시 짬(1 s 에 한 번 — 예전에는 목표를 한 걸음 비워 그 걸음에 제자리 회전이 나와 맴돎),
  경로 없음 · 충돌 검사 막힘 · 회전 막힘이 1 s 이어지면 물러나기(목표 하나에 3 번, `nav_nopath_backup_s` · `nav_backups` — 가구 모서리·문틀에 붙어 끼임),
  깊이 층 걷어내기: 저장 지도 벽 둘레 0.15 m 안(`nav_wall_ring_m` — 자세 흔들림으로 벽 깊이 표시가 문틈으로 번져 0.70 m 문이 약 0.45 m 로 보였음),
  바닥이 보인 칸(`nav_floor_tol` 0.02 m · `nav_floor_range` 2.5 m — 깊이 층은 띠 안 점으로만 지워서 지나간 사람 자취가 열린 바닥에 남아 길을 막았음).
  라이다 지도 막힘 칸 둘레 0.15 m 안(`nav_occ_ring_m`, 4 차 — 라이다가 아는 물체 둘레 깊이 번짐이 문과 문 앞 상자 사이 0.60 m 틈을 지도에서 닫았음).
  못 간 자리 둘레 지도 그림: `nav_dump_dir`. 계획 반경은 env.yaml `plan_margin` 0 (0.293 → 0.222 m, 탐사와 같은 값).
- 닿음 뒤 재출발 (3 차, 2026-11-21 — `con_mask` 를 켰을 때만. 기본은 2026-11-25 부터 닿음으로 안 멈춤): 주행 목표 중 닿음 감지면 목표를 버리지 않고 멈춤 → 닿음 신호가 1 s 없으면(사람이 비킴 등, 5 s 지나면 그냥) 물러나기 → 다시 계획
  (Nav2 기본 BT 복구 차례 Clear → Spin → Wait 5 s → BackUp 0.30 m 의 기다림·물러나기와 같은 뜻). 목표 하나에 3 번(`nav_contacts` · `nav_contact_clear_s` · `nav_contact_wait_s`),
  넘으면 예전처럼 닿음으로 멈추고 못 감. 진단 걸음 기록: `nav_log` (파일 경로).
- 좁은 틈 (3 차): 주행 목표 동안만 경로 무게 경계 0.3 → 0.25 m (`nav_weight_mid_dist`) — 0.60 m 틈의 가운데 띠가 무게 2 가 되어 틈 앞에서 경로가 지그재그로
  꺾이며 들어갔다 물러나기를 되풀이하던 것이 줄어듦. 탐사에 같은 값을 쓰면 표준 묶음 AUC180 −0.05 라 탐사는 env.yaml 0.3 그대로.
  (해 보고 뺀 것: 물러나기로도 못 빠질 때 라이다로 빈 쪽 곧게 가기 — 깊이로만 보이는 사람·낮은 물체 쪽으로 가 시뮬 사람 닿음이 늘었음)
- 끼임 연쇄 (6 차, 2026-11-21): 탐사 막힘 처리가 후진 없음(env.yaml `recovery.backup: false`)이라 노드가 시킨 물러나기도 한 걸음도 안 움직였음 —
  시킨 물러나기(`RobotEnv::start_backup`)는 그 설정과 상관없이 물러남(탐사는 시키는 쪽이 없어 그대로). 지역 계획기는 막힘 곁에 붙어 있을 때 거리 장 한 눈금
  (칸 / 3) 아래까지 허용 — 막힘을 곁에 두고 나란히 지나가면 칸 값이 한 눈금 작아져 모든 궤적이 막혔음 (탐사 표준 묶음 통과). 끼여 못 간 자리에서
  다음 목표가 오면 계획 전에 먼저 물러남(`nav_same_spot_m` 0.15 m) — 끼임 하나에 뒤 목표들이 8 s 만에 줄줄이 못 가던 것.
- **7 차 (2026-11-21 — 뒤로 안 감 · 애초에 안 끼이게, 보고서 `limo_upper_keep/reports/obstacle_nav.md` 15 절)**: 위 2 · 3 · 6 차의 물러나기(끼임 · 닿음 뒤 · 같은 자리)는 모두 뺐다 —
  주행 목표 중 뒤로 가는 명령(v < 0)은 하나도 안 나감. 대신
  - 지역 계획기는 **어느 자세든 제자리에서 돌 수 있는 곳에만** 선다(로봇 가운데 ↔ 막힘 표면 ≥ 몸통 외접원 0.194 + 0.012 m, 계획 반경 0.2345 m 칸 가운데 기준).
    그래서 끼여도 제자리 회전 → 앞으로 빠져나옴 (이미 그 안이면 몸통 둘레 틈이 줄지 않고 가운데가 2 cm 넘게 더 안 들어가는 걸음만). 막힘 거리는 정확한 거리 변환 + 쌍선형 보간(6 차의 "한 눈금 아래 허용" 땜질 없음).
  - 막힘이 1 s 이어지면 다시 계획(`nav_stuck_replan_s`), 경로 없음이면 목표 쪽을 바라봄(`nav_look_s` · `nav_looks` — 카메라 시야 밖 깊이 표시를 보고 걷어내게),
    아래층이 포기해도 다시 짬(`nav_retries`). 경로 쪽이 90° 넘게 벗어나면 제자리 회전 먼저(`nav_turn_first` — 좁은 틈 · 전선 끝에서 맴돌던 것, 탐사는 끔).
    저장 지도로 채운 칸도 계획 범위에 넣음 (가구에 가려 라이다가 못 본 방의 목표도 경로가 나옴).
  - 경로 미리 보기: 0.2 s 마다 경로 앞 0.3 ~ 2.0 m 가 새로 막혔으면(깊이로 막 본 낮은·매달린 것) 다음 계획을 기다리지 않고 바로 다시 짬 (`nav_check_*`).
  - 사람: 라이다 점을 군집으로 묶어 중심을 칼만 필터로 추적, 예측 자리를 궤적 충돌 · 비용에 넣음. 주행 목표 중엔 사람 길 위면 앞 · 회전으로 비켜 선 뒤 기다림
    (`nav_people_hold` — 탐사는 끔), 추적 점은 저장 지도가 빈 칸이고 막힘에서 0.25 m 밖인 곳만(`nav_track_static_map` · `nav_track_margin_m`), 사람이 0.5 ~ 3 s 전에 있던 자리의 깊이 표시는 지움(`nav_trail_*`).
    10 차(2026-11-22, 주행 목표만): 폭이 다리만 한 군집 둘을 사람 하나로 묶음(`nav_leg_pair_m` — 걷는 사람은 디딘 다리가 멈춰 보여 다리마다 추적하면 움직임으로 못 믿음),
    사람 길 위에 서게 되면 사람에게서 멀어지는 궤적은 허용(`nav_people_escape`), 움직이는 사람 둘레는 경로 계획에서 빼 지역 계획기가 예측으로 피함(`nav_plan_skip_*` —
    사람 점을 둘러 짠 경로가 사람이 움직일 때마다 뒤집혀 사람 길 위에서 맴돌았음), 추적 거름을 통과한 맞음이 떠난 칸 둘레에서 라이다 면을 가로지르는 깊이 표시(다리 · 몸)를
    지움(`nav_vacate_*` — 움직임으로 못 잡힌 사람 자취가 구석 목표 뒤 경로를 막았음, 매달린 상판 · 바닥 물체 표시는 그대로). 진단 `trk_diag_log` (걸음마다 추적 거리 안 라이다 점 · 거름 비트).
  - 깊이 층 높이 띠 0.02 ~ 0.25 m (아래 끝 = LIMO Pro 바닥 틈 24 mm 에서 4 mm 여유 — 그보다 얇은 전선은 밟고 지나감, 굵은 것은 피함, 차체 높이 아래 매달린 책상 상판 · 선반 밑 — 발사대 위 끝 0.29 m 까지는 못 덮음). 0.03 m 아래(전선 띠)는 1.0 m 안만 표시.
    벽 둘레 · 라이다 막힘 둘레 · 라이다 빔이 지나간 칸(`nav_lidar_clear_m` 3 m) 지움은 라이다 면 높이에 걸친 표시만, 바닥 칸 지움(`nav_floor_tol` 0.018 m — 띠 아래 끝보다 작게)은 바닥에 닿은 표시만 · 같은 장에 보이는 물체 칸은 빼고
    → 매달린 것 · 전선 표시가 지워지지 않음. 범퍼 앞 0.35 m 카메라 사각은 층 기억으로.
  - 통합 뷰어(`viewer.yaml` 묶음 "우리 회피·탐사"): `/explore/plan_map`(100 라이다 · 99 약한 막힘 · 90 깊이 낮은 층 · 70 깊이 높은 층 · 50 깊이 · 30 사람 예측),
    `/explore/plan_path`(A* 경로) · `/explore/lp_traj`(고른 궤적) · `/explore/footprint` — `viz` · `viz_period_s` 0.5 · `viz_range_m` 4.0.
- 시뮬(Webots) 덮어쓰기 `config/explorer_sim.yaml`: 깊이 카메라 자리(Webots 모델은 실물보다 낮고 수평 — 실측 TF), 깊이 32FC1 도 받음.
- 시뮬 확인 (2026-11-20, `limo_fire_obstacles` — 문 0.70 m + 문 앞 상자 · 낮은 상자 · 막다른 칸 · 구석 · 뜬 판 · 걷는 사람, 3 판씩, 보고서 `limo_upper_keep/reports/obstacle_nav.md`):
  | | 도착 | 형상 닿음 | 사람 닿음 | 10 s 갇힘 (그중 구석) | 맴돎 | 문 앞 상자 머뭇거림 |
  |---|---|---|---|---|---|---|
  | Nav2 (기본, RPP) | 22/27 | 1 (낮은 상자) | 4 | 7 (4) | 0 | 34.6 · 204.8 · 5.0 s |
  | 이 서버 1 차 (c26a208) | 11/27 | 0 | 0 | 2 (0) | 2 | 38.3 · 26.9 · 47.1 s |
  | 이 서버 2 차 (계획 반경 0.222 · 깊이 층 걷어내기 · 끼임 물러나기) | 18/27 | 0 | 8 (한 판에서 7) | 1 (0) | 1 | 3.4 · 20.4 · 5.4 s |

  2 차는 판마다 2/9 · 7/9 · 9/9 (2/9 판은 멈춰 선 로봇에 걷는 사람이 걸어 들어와 닿음 감지로 멈춘 뒤 다음 목표들이 곧바로 닿음으로 끝남 — 시뮬 사람은 안 비킴).
  막다른 칸·구석은 두 판에서 모두 들어갔다 나옴. 문 앞 0.60 m 대각 틈은 3 판 중 2 판 지남. **Nav2(22/27)에 못 미쳐 기본값은 Nav2 그대로**.

## 합친 탐사 (`explorer` — 위층 규칙 + 아래층 A*, 2026-11-16)

> **구성:** 위층 규칙(`scripts/cand_view.h` 후보 0 번 = 점수 1 등, 지금 목표 붙듦 — `Ctl::cand_pick`) + 아래층 A* 경로 추종(규칙 추종기 — 유일한 아래층).
> 노드에는 이 위층 하나만 있다 — 기준선 위층(fuel · slot0)은 2026-11-18 노드에서 빼고 시뮬 도구(`low_explore_check --upper …` · `combine_run`)에만 남겼다.
> 위층 언어 모델(로봇 안 서버에 묻던 것)은 2026-11-23 에 지웠다 — 쓰지 않는다. 그때 코드는 이 커밋 전 이력에.
> 실행: `ros2 launch limo_fire_bringup real.launch.xml`(로봇 · Cartographer · 인식 · 탐사 `/app` · 통합 뷰어 한 번에, 탐사는 꺼진 채) → 리모컨 SWB 위 + 뷰어 탐사 단추. 멈춤은 SWB 내림.

**한 프로세스 · 한 스레드 (2026-11-18)**: `app.launch.xml` 이 `/explore/explorer` 를
컨테이너 `/app` 하나(`component_container` — 실행기 스레드 하나)에 올린다(11-18 ~ 11-20 에는 인식 둘도 같은 `/app` 에 있어, 그 스레드가 영상을 GPU 에 걸고 → 끝난 탐지를 물체 지도에 넣는 일도 했다). 그 스레드가 `/scan` 한 장마다 걸음 하나
(`on_scan_tf`: 감각 `sense` → 깊이 `read_depth` → 위층 `decide` → A* 추종 → `publish_cmd`). 오래 걸리는 것(TF)은 묻기만 하고 기다리지 않는다.
11-20 부터 인식은 `/perception_container`(`perception.launch.xml`)에 따로 뜬다. `app.launch.xml` 은 손으로 띄우지 않고 `real.launch.xml`(실물) · `sim.launch.xml`(시뮬)이 include 한다 (2026-12-13 부터 — `stack`·`perception` 인자는 없앰). 프로세스·스레드·토픽 표는 [docs/runtime_io.md](../../../docs/runtime_io.md).

시뮬(`low_explore_check` · `combine_run`)과 **같은 코드·같은 값**으로 로봇이 탐사한다. 위층이 로봇이 쌓은 지도에서 목표를 고르고(결정 차례 1 s), 아래층 규칙 추종기(로봇 지도 A* `plan_ref.h` + 경로 추종 `path_step_*` — `RobotEnv::low_act` 계층형 가지)가 0.1 s 마다 `/cmd_vel` 을 낸다.
Nav2 는 쓰지 않는다. Cartographer 는 지도 자세(TF `map → base_link`)만 준다. 관측 설정은 `train/explore/sim/config/env.yaml` 그대로.

| 차례 | 실물 노드 | 시뮬 (`train/explore/sim/tools/low_explore_check` · `scripts/combine_run`) |
|---|---|---|
| 설정 | `RobotEnv` 합친 탐사 모드 — 목표는 위층, 탐사 판 끝 규칙, 막힘은 신호만 | `low_rl 1` · `low_explore 1` |
| 결정 때 | 걸음 % 10 == 0 또는 다시 결정 | 같음 |
| 위층 규칙 | 결정 차례마다 `Ctl::decide` → 후보(`scripts/cand_view.h`) 만들기 → 0 번 후보(점수 1 등), 지금 목표 번호가 있으면 붙듦(`Ctl::cand_pick`) | `low_explore_check --upper cand` |
| 아래층 | 규칙 추종기: 고른 후보의 서는 자리까지 A* 경로를 짜 따라감, 막히면 복구(물러나기·목표 포기 — `hier_path.h`) | 같은 함수 |
| 목표 없음 | 규칙 추종기의 제자리 회전 | 같음 |
| 다시 결정 | 통과 · 경로 끝 밖 · 경로 없음 · 막힘 신호 → 경로 끝 밖·없음·막힘은 그 칸 0.5 m 를 10 s 피함 | 같음 |
| 끝 | 지도 닫힘 + 지도 진척 없음 10 s (성공) · 진척 없음 · 시간 → 명령 0, `/explore/done` true | `finish_step` |

위층 결정·목표 넘기기는 `train/explore/scripts/low_explore_ctl.h` 하나를 노드와 확인 도구가 같이 쓴다.
launch 인자는 `dry_run` · `record` 등뿐이고, 나머지 값(`camera_layer` · `contact_resume_s` …)은
`config/explorer.yaml` 에서 바꾼다. 2026-11-17 에 실물에서 안 쓰던 값(`cam_base_h`·`color_topic`(카메라 키프레임 기억)·`close_lidar`·`slot_vp`·`obs_all`·`frontier_cache`·`frontier_check_every`)과 `~/goto`·`~/goto_face` 를,
2026-11-18 에 기준선 위층(`upper`·`fuel_*`)을, 2026-11-23 에 위층 언어 모델 값 전부와 그것만 쓰던 사람 따라가기(`follow_*`) · 물체 후보 감독(`goto_*` · `instruction_limit_s`)을 지웠다 —
시뮬 비교·점검 쪽 옵션은 `low_explore_check` 에 남아 있다.

**멈춤 조건 (명령을 0 으로)**

| 조건 | 동작 |
|---|---|
| 처음 · `/explore/enable false` | 명령 0 (`idle`). `/explore/enable true` 로 켬 — **리모컨이 오토일 때만 켜진다** |
| 리모컨이 오토가 아님 (`/rc_state` `buttons[1]` ≠ 2 — SWB 위가 2) 또는 `/rc_state` 0.5 s 넘게 안 옴 | 명령 0 · 꺼짐 (`paused`). **다시 오토로 바꿔도 저절로 안 감 — `/explore/enable true` 를 다시** |
| 라이다·TF·오도메트리 0.3 s 넘게 안 옴 | 명령 0, 돌아오면 이어 감 |
| ~~닿음~~ — **안 멈춤 (2026-11-25, 기본 `con_mask: 0`)** | 닿음 신호(`train/explore/sim/include/contact.h` `sense_step` — 라이다 1 · 깊이 2 · 멈춤 4 · 지도 8 · 바퀴·자이로 32 · 가속 64)는 `/explore/status` 에 "닿음 신호 n (안 멈춤)" 으로 알리기만. `con_mask` 를 0 아닌 값(옛 71)으로 주면 그 신호에 명령 0 · 꺼짐 (`contact_resume_s` 뒤 저절로 켬) |
| 끝 (위 표) | 명령 0 · `done` |
| `/explore/reset` (std_srvs/Trigger — 지도 초기화 `map_reset` 이 부름) | 명령 0 · `idle`. 판·로봇 지도·본 칸·깊이 층·실패 자리와 다시 켬 이어 쓰기를 버림 — 다음에 켜면 새 지도 틀의 지금 자리에서 새 판 |

- **닿음으로 안 멈춤 (2026-11-25 사용자 결정)**: 실물 1124 에서 가까이만 가도 '닿음' 으로 서서 네 번 다시 눌러야 했다(깊이 헛표시 등). 탐사 · 물체로 가기 · 순찰 모두
  닿음 신호로는 서지 않는다. 미리 피하기는 그대로다 — 경로 계획(지도 · 지금 스캔 · 깊이 층), 지역 계획기의 단단한 충돌(몸통 외접원 0.194 + 0.012 m 안으로 더 안 감),
  충돌 감시(Nav2 collision_monitor 꼴 — 2 s 안에 닿을 명령을 줄임). **진짜로 부딪히면**: 센서가 본 것이면 더 가까워지는 명령이 안 나가 그 자리에서 돌아 나오고(2 s 막히면
  그 목표를 버림 — `recovery.goal_abort`), 센서가 못 본 것(라이다 면 밖 · 카메라 시야 밖)에 박아 바퀴가 서면 `stuck_drop_s`(1 s) 뒤 그 목표를 버리고 그 둘레를 10 s 피해
  다른 데로 간다. 바퀴가 헛돌며 미는 경우는 10 s 동안 0.3 m 를 못 가면(`follow.stall_*`) 같은 처리. 그동안 모터는 계속 민다 — 사람 · 깨지는 물건 곁에서는 리모컨(SWB)으로 끌 것.
- `dry_run:=true`(기본): `/cmd_vel` 발행자를 아예 안 만들고 같은 명령을 `/explore/cmd_debug`(TwistStamped)에만. dry run 에서는 닿음의 "멈춤" 신호(명령 대비 바퀴 정지)를 뺀다 — 명령이 안 나가 늘 참.
- `max_speed`: 기본 = 시뮬 한도(자르지 않음). 토픽: `/explore/state`(idle · running · paused · done) · `/explore/status`(한 줄 — 까닭·리모컨·목표·명령·시간) · `/explore/done` · `/explore/goal`(지시 글) · `/explore/goal_status`.
  `debug:=true`(`real` · `sim.launch.xml` 은 켬)일 때만 화면 표시 토픽 `/explore/goal_marker` · `/explore/candidates` · `/explore/candidates_text`, `cmd_debug` 는 dry run 이거나 debug 일 때.
- `/explore/candidates` (MarkerArray, map 틀, 결정마다): 새 후보(`train/explore/scripts/cand_view.h`)마다 구(서는 자리)·글(글자 · 안정 번호 · 예상 넓이/시간)·덩어리 대표 칸까지 선·덩어리 프론티어 칸, 색 초록 보통 · 파랑 지금 목표 · 주황 실패 기억 · 회색 쉬는 덩어리, 로봇 자취(60 s). 통합 뷰어의 Candidates 표시.
- 통합 뷰어 탐사 칸: `paused` 면 상태 줄에 까닭.
- 리모컨 칸 확인: 녹화 `1103_M_drive3`(리모컨으로 몬 것)의 `/rc_state` buttons 는 모두 `[3, 1, 3, 3]`, `1104_M_cmd_mix`(ROS 명령으로 몬 것)는 모두 `[3, 2, 3, 3]`.

| 확인 (이 PC, 2026-11-16) | 결과 |
|---|---|
| `train/explore/sim/tools/low_explore_check` — CPU 시뮬과 `RobotEnv` 가 각자 위층 결정, 시뮬 라이다 장·감각·깊이를 `RobotEnv` 에 넣고 걸음마다 비교 | bookstore · small-house, 씨앗 1~3, 사람 0 · 2, 800~2500 걸음: 위층 명령 · 준비 뒤 경로(목표 칸 · 경로 점) · 명령 · 판 끝 **비트 같음** (목표 없는 걸음 포함). 위층 slot0 · fuel · cand 모두. `--node-obs` 면 실물 쪽을 노드와 같은 관측 설정으로 |
| `train/explore/sim/tools/low_explore_replay` — 노드 녹화(`record:=`)를 `RobotEnv` + 위층만으로 다시 돌려 결정마다 까닭(주기·통과·경로 없음·막힘)·목표·뜀·목표 없음 까닭·닫힘을 적음, 지도 그림(`--pgm`) | 그때 설정(`--fuel-hyst 0 --fuel-vp-min 0 --fuel-vp-clear 0`)으로 `1116_fuel_rl_1` 659 / 659 · `1116_slot0_1`(`--upper slot0`) 86 / 86 관측 비트 같음 (531e7fc 위). 녹화 꼴은 판 4(`sim/tools/low_node_rec.h`), 옛 판 1~3 도 읽지만 그 뒤 위층·깊이 층이 바뀌어 1116 녹화의 명령은 지금 코드와 다름 |
| 녹화 `1104_M_cmd_mix` (깊이 정렬) 에 `explore.launch.xml` dry run (`map_frame:=odom`, `use_sim_time:=true`, 그때 위층 fuel + 아래층 RL) | 발행자에 `/cmd_vel` 없음. 켬 뒤 결정 141 · 통과 24. x86 한 코어: 걸음 7.3 · 관측 2.1 · 위층 평균 12 ms (최대 22) — 그 뒤(2026-11-17, 한 스레드 · 안 쓰는 관측 끔) `1116_fuel_rl_1` dry run 걸음 5.53 · 위층 8.9 ms |
| 리모컨 (녹화 대신 손으로 낸 `/rc_state`) | 수동(1) → paused · 다시 오토(2) → 그대로 paused · `/explore/enable` → running · 안 옴 → paused · 안 오는데 `/explore/enable` → 거절 |

젯슨 Orin Nano (2026-11-17, 한 스레드): 걸음 약 5.9 ms · 위층 결정 약 9.5 ms — 0.1 s 걸음 안에 넉넉히 듦.

### LIMO 가 갈 수 있는 곳 — 데이터시트 기준 (2026-11-25)

회피 · 지나가기의 기준은 차체 사양에서 나온다. 출처: AgileX [LIMO Pro user manual](https://github.com/agilexrobotics/limo_pro_doc/blob/master/Limo%20Pro%20user%20manual(EN).md)
사양표(62 ~ 104 행) · [공식 제품 페이지](https://global.agilex.ai/products/limo-pro) · [Weston Robot LIMO Pro 사양](https://westonrobot.github.io/docs-legacy/robot_user_guide/agilex/limo_pro.html)(인휠 모터 표),
바퀴 치수는 공식 URDF `limo_ros2 limo_description/urdf/limo_four_diff.xacro`. 실측으로 정한 값은 `train/explore/sim/analysis/real_limo.md`.

| 데이터시트 | 값 | 탐사가 쓰는 값 (`train/explore/sim/config/env.yaml`) | 그래서 |
|---|---|---|---|
| 전체 크기 L × W × H | 322 × 220 × 251 mm | `body.footprint` 0.32 × 0.22 (+ nav2 패딩 0.02) · 깊이 층 위 끝 0.25 m | 폭 0.22 m 보다 좁은 틈은 못 지남. 0.25 m 아래에 매달린 것(상판 · 선반 밑)은 장애물. 발사대 총신 위 끝은 0.294 m — 0.25 ~ 0.29 m 에 매달린 것은 아직 못 봄 |
| 4 륜 차동 = 제자리 회전 (회전 반경 0 — 아커만은 0.4 m) | 몸통 외접원 반지름 √(0.161² + 0.11²) = 0.195 m | 지역 계획기 단단한 반지름 0.194 + 0.012 m · 경로 계획 반경 0.222 + 0.01 m | 어느 자리에서든 돌아 나올 수 있는 곳만 감: 가운데 ↔ 막힘 표면 ≥ 0.21 m, 통로 폭 약 0.45 ~ 0.5 m 부터 (5 cm 칸). 뒤로는 안 감 (라이다 뒤 140° 사각) |
| 최소 지상고 | 24 mm | 깊이 층 아래 끝 0.02 m | 20 mm 보다 얇은 전선은 밟고 지남, 굵으면 피함 |
| 무부하 최고 속도 | 1 m/s | 경로 속도 `action.path.v` 1.0 | 곧게 갈 때만 냄 |
| 인휠 모터 정격 200 rpm · 무부하 315 rpm, 바퀴 반지름 0.045 m | 정격 0.94 m/s · 무부하 1.48 m/s | `drive.wheel_limit` 돌 때 바퀴 한도 0.92 m/s (실물 1124 녹화) · 바퀴 기하 k 0.2 m | **굽을수록 느림**: 곡률 κ 로 돌 수 있는 속도 ≤ 0.92 / (1 + 0.2 κ / 0.88) — 회전 반지름 1 m 0.75 · 0.5 m 0.63 · 0.25 m 0.48 m/s. 지역 계획기가 이 속도까지만 명령 |
| 조향 특성: "Slippage during steering, and large tire wear" (미끄럼 조향) | — | `drive.turn_slip` 0.88 (달리며 돌 때 몸통 ω / 바퀴 ω, 실측) | 달리며 돌면 몸통이 바퀴보다 12 % 덜 돎 — 그만큼 명령 ω 를 더 줌. 제자리 회전은 "serious tire wear" — 지역 계획기가 덧비용(`weights.rotate`)을 줘 꼭 필요할 때만 |
| 최대 등판 | 20° | 없음 (평지 가정) | 턱 · 경사는 판단 안 함 — 깊이 층이 0.02 m 넘는 턱을 장애물로 봄 |
| 윤거 175 · 축간거리 200 mm, 무게 4.8 kg | — | (참고) | 펌웨어의 왼·오른 바퀴 나눔은 k 0.2 m (`/motor_states` 회귀) |

### 곧게 달리고 한 번에 꺾기 · 목표 붙들기 (2026-11-25)

사용자 요구: 빙글빙글 · 지그재그 · 섰다 가기 없이 빠르게, 목표가 수시로 바뀌지 않게. 실물 1124 녹화(목표 바뀜 22 /분 — 번호 끊김 8 · 덩어리 사라짐 7 ·
점수에 밀림 4 · 같은 번호 자리 옮김 3)와 시뮬 걸음 자취로 원인을 나눠 넷을 바꿨다 (값 · 근거는 `train/explore/sim/config/env.yaml` `local_planner.track` ·
`camera_obstacles.min_height_slope`, `train/explore/scripts/low_explore_ctl.h` `hold_*`, 수치는 `limo_upper_keep/reports/explore_fast_1125.md`).

| 무엇 | 전 | 후 |
|---|---|---|
| 지역 계획기 궤적 | 곡률 둘짜리 열린 고리 546 개 + 지평 내내 도는 제자리 회전 2 개. 좁은 곳에서는 빠른 궤적이 모두 지평(1.5 s) 안에 걸려 가장 느린 0.15 m/s 로 기고, 앞이 막히면 왼 · 오른 회전이 번갈아 이겨 제자리에서 흔듦 (시뮬 한 판 47 s) | **경로 따라가기 궤적**을 더함: 경로 앞 점을 보고 달리며 도는 닫힌 고리(pure pursuit) — 거의 뒤돌아야 할 때(방향 차 2.4 rad 넘음)만 그 자리에서 한 번에 돌고(트인 자리에서만) 곧게 출발. **제자리 회전은 경로 앞 점 방향까지만** 돌고 섬, 돌기 시작하면 다 돌 때까지. 앞 점 방향에 맞췄는데 앞으로 갈 궤적이 없으면 막힘으로 넘겨 2 s 뒤 그 목표를 버림 |
| 좁은 틈 | 경로(칸 가운데 줄)가 틈 한쪽으로 몇 cm 치우치면 단단한 반지름에 걸려 못 지남 | 경로 앞 1.2 m 의 점들을 틈이 가장 넓은 자리로 옮긴 **가운데 줄**을 따라감 (차체가 제자리에서 돌 수 있는 폭 0.41 m 부터) |
| 위층 목표 | 덩어리 번호 · 점수로 1 s 마다 다시 고름 — 덩어리가 갈라지거나 시점 칸이 옮겨질 때마다 목표가 바뀜 | **자리 붙들기**: 고른 목표 칸을 닿음 · 실패 · 볼 것 없음(그 자리 예상 새 넓이 < 1 m² 또는 고를 때의 25 %) · 곁에 새 막힘이 보일 때까지 붙듦. 목표가 없을 때는 0.2 s 마다 다시 봄 |
| 깊이 층 | 높이 0.02 m 넘는 점은 2.5 m 까지 표시 — 숙임 1° 가 2.5 m 에서 4.4 cm 라 먼 바닥이 장애물로 찍힘 | **멀수록 높은 것만**: 수평 d m 의 점은 높이 ≥ 0.02 + 0.02 d 일 때만 (2.5 m 에서 7 cm). 가까이 오면 낮은 것도 표시. 전선처럼 0.02 m 아래는 그대로 밟고 감 |

탐사 표준 묶음(현실 특성 시뮬, 맞추기 64 · 확인 64 · 새 씨앗 128 판): 평균 참 속도 0.50 ~ 0.53 → 0.57 ~ 0.59 m/s · 곧게 감 36 ~ 38 → 44 % · 가다가 섬 7.5 ~ 8.5 → 4.6 /분 ·
목표 바뀜 17 ~ 18.5 → 12 ~ 14 /분 · 닿음으로 끝난 판 16 → 6 (256 판) · AUC180 짝 차이 −0.008 ± 0.057 · +0.026 ± 0.045 · −0.004 ± 0.031. 실물 방 장면(lab_1116b 48 판):
0.49 → 0.55 m/s · 가다가 섬 8.9 → 5.7 /분 · 닿음 13 → 0 판 · 제자리 회전 14.7 → 14.9 % (그대로). 최고 속도의 0.7 에는 못 미친다 — 남은 몫은 보고서 "무엇이 막나" 절.

### 물체로 가기 — 안 가던 까닭 · 멀리 못 가던 까닭 · 직진 견줌 (2026-11-26)

사용자 관찰(실물): ① 직진 → 꺾기 → 직진이 빠를 것 ② 먼 물체는 그 자리로 못 감 ③ 가끔 '가기' 를 눌러도 안 감. 근거 · 수치는 `limo_upper_keep/reports/goto_explore_1126.md`,
시뮬 재기 도구 `train/explore/sim/tools/goto_check` (노드 쪽 `RobotEnv` 가 시뮬 세계를 몲 — 저장 지도 · 깊이 층 걷어내기 · 끝 판정 · 막힘 처리가 노드와 같음).

| 까닭 (근거) | 고친 것 |
|---|---|
| 경로가 없는 목표에서 **15 s 서 있다가** '진척 없음' — 아래층이 포기하고 다시 짜는 사이 '경로 없음' 시계가 늘 0 으로 돌아가 5 s 판정이 안 남 (goto_check 288 목표 중 53 목표가 10 s 넘게 섬) | 쉬는 걸음은 시계를 되돌리지 않음 (`task_sup.h`) → 10 s 갇힘 53 → 3. 못 갈 때 5 s 안에 "못 감: 지도에서 목표까지 경로 없음". 대가: 기다리면 길이 보이던 6 목표가 못 감으로 (도착 236 → 230 — `nav_nopath_s` 10 s 는 갇힘 57 로 되돌아가 안 씀) |
| 서 있는 동안 화면은 '가는 중' 그대로 | 가는 동안 생긴 일을 `/explore/goal_status` 에 "가는 중: fire-1 — 까닭" 으로: 다시 계획(n/3) · 경로를 못 찾아 목표 쪽을 봄(n/3) · 지도 창 옮김 · 라이다·TF·오도메트리 끊김 / 돌아옴 |
| 다른 노드의 '모두 취소'(임무 BT `StopRobot` 은 순찰 액션에 cancel_all — `nav_action:=/explore/navigate_to_pose` 일 때 운용 화면이 순찰을 끄며 막 낸 가기 목표가 지워짐) | "○○ 로 가" 목표는 이 노드가 낸 취소(빈 지시 · 새 지시)만 받음. 멈추는 길은 빈 지시 · 탐사 끄기 · 리모컨 |
| 자기 주행 목표 서버가 아직 안 떴을 때 보낸 목표는 답이 없어 '가는 중' 에 멈춤 | 보내기 전에 서버 준비를 보고 아니면 "못 감: 주행 목표 서버가 아직 준비 안 됨" |
| 같은 물체를 두 번 누르면 앞 목표를 끝내고 새로 짜느라 한 번 섬 | 설 자리가 지금 목표에서 `goal_same_m`(0.3 m) 안이면 그대로 감 |
| **먼 물체**: 설 자리는 저장 지도(`/map`) 값 < 50 을 빈 칸으로 보고 고르는데, 경로 계획용으로 로봇 지도에 채우는 빈 칸은 ≤ 25 만이었음 — Cartographer 가 몇 번만 본 먼 칸(26 ~ 49)은 모름으로 남아 '설 자리는 있는데 경로 없음' (실물 1124 녹화 끝 지도: 로봇에서 이어지는 넓이 59.9 → 71.4 m²) | 채우는 빈 칸 문턱을 설 자리와 같게 (< `occupied_threshold`). 막힘 문턱은 그대로 65 |
| 목표가 탐사 지도 창(25.6 m, 판 시작 자리 가운데) 밖이면 바로 못 감 | 창을 로봇 · 목표 가운데로 옮겨 새 판 (`nav_window_margin_m`), 그래도 안 들어가면 거리와 함께 못 감 |

**직진 → 꺾기 → 직진 견줌 (A1)**: 실물 녹화에서 돌 때 바퀴가 헛돌며 몸이 덜 가는 몫은 작았다 (지도 자세로 잰 몸 v / 바퀴 v 0.95 ~ 1.0 — 느려지는 것은 바퀴 한도 때문이고 시뮬이 이미 냄,
`train/explore/sim/analysis/real_limo.md` "돌 때 실제로 얼마나 가나"). 시뮬에서 경로를 곧은 구간으로 펴기(`nav_straight_m` 6 m) · 거기에 크게 꺾는 곳에서 서서 돌기(`nav_rotate_angle` 0.8)를
지금 방식(경로 따라가기 — 완만하면 달리며 돎)과 같은 288 목표로 견주면 도착 시간 짝 차이 +0.08 ± 0.61 · +0.01 ± 0.59 s(차이 없음)이고 정답 충돌이 0 → 2 였다.
**2026-11-26 부터 기본으로 켬** (사용자 결정 — 실물은 직진이 확실히 빠름): 시뮬은 문턱 고르기에만 써서, 곧은 구간 6 m 에서 서서 도는 각을 0.6 · 0.8 · 1.2 · 1.6 rad 로 견주고
(맞추기 288 + 확인 144 목표) 도착 시간은 모두 같으며(±0.5 s 안) 정답 충돌이 끔과 같은 0 인 `nav_rotate_angle` 1.2 를 고름 (0.8 은 도착 +4 · 충돌 2, 1.2 는 도착 −4 · 10 s 갇힘 10 → 15).
옛 동작은 `nav_straight_m: 0.0` · `nav_rotate_angle: 0.0`. 탐사 경유지는 그대로(아래 — 탐사 표준 묶음에서 AUC 가 안 나아짐).

### 탐사 경유지의 직진 · 좁은 통로 (2026-11-26 — 잰 것, 바꾼 것 없음)

- **경유지는 지금도 부분적으로만 직선 구간**: A* 칸 경로를 앞에서부터 직선으로 이어 붙이다 처음 끊기는 데서 꺾고 구간은 2 m 상한 (`hier_path.h path_simplify`),
  지역 계획기는 그 꺾은 선을 경로 따라가기(pure pursuit — 2.4 rad 넘게 꺾일 때만 서서 돎)로 감. 물체로 가기 첫 경로가 1 m 에 1.5 ~ 2 구간 (평균 0.5 ~ 0.7 m).
  직선으로 닿는 가장 먼 칸까지 펴는 판(`env.yaml action.path.straight`)을 탐사 표준 묶음 64 판에 견주면 t90 +11.4 ± 7.7 s · 닿음 1 → 5 판이라 끔 (env.yaml 주석).
- **좁은 통로에서 멈칫 · 제자리 회전** (2026-11-26 다시 잼): 위 "깊이 층의 외톨이 표시가 문을 닫음" 은 **재기 도구 잘못**이었다 — goto_check 가 시작 자리를 바꾼 첫 걸음에
  옛 자리에서 그린 깊이 영상을 층에 넣어, 문틈 안에 벽 점이 찍힌 채로 남음(너머가 3 m 밖이라 지우는 광선도 없음). 고친 도구로 좁은 틈 45 판 지남 13 → 30 (깊이 층을 뺀 31 과 같음 — 0.6 · 0.7 · 1.0 m 모두 9/9,
  0.5 m 3/9 · 0.4 m 0/9 는 계획 반경 몫). 외톨이 거르기(한 장에서 그 칸 + 8 이웃 점 2 개 미만이면 표시 안 함 — Nav2 STVL `voxel_min_points` · PCL 반지름 외톨이 거르기 꼴)는 만들어 쟀으나
  틈 장면 그대로(30 → 30)이고 탐사 맞추기 · 확인 · 사람 2 묶음 96 판에서 닿음으로 끝난 판 1 → 6 · 정답 충돌 0.016 → 0.131 /100 m(AUC180 +0.017 ± 0.025) — 진짜 낮은 장애물을 놓쳐 **넣지 않음**.
  실물 녹화(1123 real2 · real3 · 1116 둘)를 다시 돌려도 층 표시가 1 % 만 줄어 실물 헛표시도 외톨이가 아님.
  시뮬 통로 안 헛표시의 실제 까닭은 **돌 때 깊이 영상이 자세보다 늦은 것**(시뮬 `sensor_model.yaml depth.latency` 0.06 ~ 0.10 s — 1.5 rad/s 면 7°, 1.5 m 에서 벽이 통로 안 10 cm 에 찍힘).
  늦음만큼 앞 자세로 놓는 맞춤도 만들어 실물 녹화로 쟀으나 녹화마다 맞는 늦음이 달라(node_stats '깊이 시각 어긋남': 1116_fuel_rl_1 0.100 · 1116_slot0_1 0.050 · 1123 real2 0.025 · real3 0.000 s)
  1123 녹화에선 라이다 빈 칸 헛표시가 36.3 → 48.9 로 늘어 **넣지 않음**. 1123 녹화로 보면 시뮬 깊이 늦음 값이 지금 노드보다 큼 — 다음 실물 녹화로 다시 맞출 것 (맞추기 값은 다른 작업 몫이라 안 바꿈).

### 문 · 비상구로 가기 · 문 너머 방 물체로 가기 (2026-11-26)

사용자 관찰(실물): 불 앞으로는 가는데 문 앞으로는 잘 안 감 · 멀리 있는 것, 문 지나 다른 방 물체로도 가야 함. 시뮬 재기 `train/explore/sim/tools/goto_check --object`
(노드 rule_goto 와 같은 `object_pick.h plan_goto` — 지금 지도로 설 자리를 고르고, 없으면 다가가기로 가서 지도를 넓히고 다시 고름. `--known` · `--known-r` 로 저장 지도를 일부만 줌).

| 까닭 (근거) | 고친 것 | 시뮬 전 → 후 |
|---|---|---|
| 물체가 아직 모르는 방에 있으면(문 너머 · 지도에 안 그려진 곳) 설 자리 BFS 가 못 닿아 바로 "못 감: 설 자리 없음" | 설 자리가 없으면 물체에 가장 가까운 이어진 빈 칸(둘레 `stand_clear_radius` 가 빈 칸, 이어짐은 `goal_approach_pass_radius` 0.2 m)으로 가서 넓어진 지도로 다시 고름 (`goal_approach_hops` 4 번, 한 번에 `goal_approach_min_gain_m` 0.3 m 는 다가가야 함). 화면: "가는 중: X — 둘레가 아직 모르는 곳이라 (x, y) 까지 가서 지도를 넓힘 (n/4)" | 문 너머 방 가림막 뒤 물체(틈 장면 36 판, 저장 지도 = 출발 방만) 도착 0 → 19 · HSSD 집 64 판(저장 지도 = 시작 둘레 3 m) 0 → 33 · 지도를 다 알 때(같은 64 판) 53 → 54 · 둘 다 도착한 판 16.6 → 16.0 s (나빠지지 않음) |
| 문 자리가 문틈 너머로 찍히면(열린 문 — 깊이가 너머 방) 물체에 가까운 고리 칸이 문 너머 · 문틀 사이에 골라짐. 문틀 사이 칸은 경로 계획 반경(0.335 m)으로 못 서 계획기가 그 앞에서 멈추고 '도착' 이 안 나 제자리에서 돌다 15 s 진척 없음 | 문 · 비상구(`stand_robot_side_classes`)는 로봇 쪽 우선(고리 칸 값 = 길 칸 수 + `stand_side_weight` 1 × 고리 안쪽에서 벗어난 칸) · 설 자리는 둘레 0.35 m(`stand_clear_radius`)가 빈 칸 먼저 | 문 물체(문 · 비스듬 × 폭 0.6 · 0.7 · 1.0 × 문 자리 어긋남 0 · 0.5 · 1.0 m × 씨앗 3 = 54 판) 도착 45 → 51 · 로봇 쪽에 섬 27 → 51 · 문 앞 머뭇거림 2.09 → 1.13 s/판 · 둘 다 도착한 판 4.9 → 3.7 s |
| 다시 누르거나 다가간 뒤 다시 고를 때 반대편 고리 칸으로 바뀜 (왔다 갔다) | 앞서 고른 설 자리가 아직 설 수 있으면 그대로 (`stand_spot` keep) | — (시험 `test_object_pick.cpp`) |

남은 것: 문 너머 방 장면에서 못 간 판의 대부분은 두 번째 다리 '경로 없음' — 복도 · 비스듬한 문에서 돌 때 깊이 층이 벽을 통로 안에 찍음(위 '좁은 통로' — 시뮬 깊이 늦음).
문 자리 1 m 어긋남이면 로봇 쪽 고리(1.2 m)에 설 칸이 없어 너머 방에 섬 — 인식 쪽(limo_fire_perception `class_depth_modes`)이 문 자리를 문틀에 찍어야 함.

### 실행 (로봇)

`WS` = 이 저장소를 받은 워크스페이스 (예: `export WS=$HOME/limo_fire_ws`).

```bash
# 빌드 (한 번)
cd $WS && git pull --rebase --autostash && source env.sh
colcon build --packages-select limo_fire_explore limo_fire_navigation limo_fire_perception limo_fire_viewer && source install/local_setup.bash

# 터미널 1 — 로봇 한 번에: 센서·섀시·EKF + Cartographer + Nav2 + 인식 + /app(explorer, 꺼진 채) + 통합 뷰어
#   (대시보드 limo_base 가 떠 있으면 robot:=false — 섀시 포트는 하나만. PC 에서 볼 때는 viewer:=false, PC 에서 viewer.launch.xml robot:=<로봇 IP>)
#   real.launch.xml 은 탐사에 dry_run:=false 를 넘긴다 — dry run 을 고르는 인자가 없어, ▶ 를 누르면 (리모컨 오토일 때) 바로 주행한다
ros2 launch limo_fire_bringup real.launch.xml

# 점검표를 다 확인한 뒤에만 — 뷰어 🗺 탐사 → ▶ 탐사 시작 (리모컨 SWB 위). 확인할 것:
ros2 service call /explore/enable std_srvs/srv/SetBool "{data: true}"    # 버튼과 같음
ros2 topic echo /explore/status          # running · 리모컨 오토 · 목표 칸 · 명령 · 시간
ros2 topic echo /explore/cmd_debug       # 낼 명령 (v ≤ 1.0 m/s, ω ≤ 3.14 rad/s)
#   리모컨 SWB 를 내렸다 올림 → /explore/state paused 로 바뀌고, 올려도 paused 그대로인지 (다시 버튼을 눌러야 running)
ros2 topic echo /explore/done            # true 면 끝 (지도 닫힘)
```

**멈추는 법** (어느 것이든): 리모컨 SWB 를 내림(오토 해제 — 섀시가 ROS 명령을 안 받고 노드도 꺼짐) · RViz 버튼 OFF ·
`ros2 service call /explore/enable std_srvs/srv/SetBool "{data: false}"` · 터미널 1 Ctrl+C (`real.launch.xml` 전체가 꺼짐. 마지막 명령이 남지 않게 SWB 를 먼저 내린다).

**실제 주행 전 점검표**
- [ ] 충전기를 뺐다 (꽂힌 채 움직이지 않는다)
- [ ] 주행할 곳이 비었다 — 사람·깨질 것 치움, 지도가 닫히는 공간(문 닫음)
- [ ] 사람이 로봇 곁에서 리모컨을 들고 있다 (SWB 를 바로 내릴 수 있게)
- [ ] 리모컨이 켜졌고 오토 모드 (SWB 위) — `ros2 topic echo /rc_state --field buttons` 의 둘째 값이 2
- [ ] 처음 ▶ 뒤 `/explore/status` 가 running, 목표·`/explore/cmd_debug` 가 말이 되고, SWB 내림 → paused 를 봤다 (`real.launch.xml` 은 dry run 없이 바로 주행 — SWB 를 바로 내릴 수 있게)
- [ ] 다른 주행 노드(Nav2 목표·click_patrol·임무 BT·teleop)가 `/cmd_vel` 을 안 낸다 — `ros2 topic info /cmd_vel` 의 발행자가 없거나 explorer 뿐
- [ ] 젯슨 시간: `/explore/status` 의 평균 걸음 + 관측 + 위층이 100 ms 안 (넘으면 멈추고 알림)

### 탐사 중 "○○ 로 가" (물체 지도)

`real.launch.xml`(인식 `perception` 기본 true)이면 YOLO 분할 + 물체 지도(limo_fire_perception)가 `/perception_container` 에 뜨고, explorer 는 `/perception/objects` 를 받는다. 지시는 explorer 가 직접 받는다.

규칙으로 바로 감 (`include/limo_fire_explore/object_pick.h`, 저장 지도 `object_goto` 와 같은 코드 — 시험 `test/test_object_pick.cpp`):
글에 물체 이름(`fire-1` · `fire_extinguisher-2` — `/perception/objects` 의 id)이 있으면 그 물체, 아니면 클래스 낱말(`goal_class_words` "소화기=fire_extinguisher" 꼴 · 클래스 이름 그대로)로
가장 가까운 그 물체 → 설 자리(`stand_dist`~`stand_dist + stand_band` 고리, `robot_radius` 안 빈 칸, 로봇에서 이어지는 칸, 물체를 봄) → 이 노드의 주행 목표 서버에 목표로 냄
(주행 목표와 같은 A* + 지역 계획기 · 도착 판정). 탐사가 꺼져 있거나 끝났어도 바로 가고, 닿으면 멈춤. `/explore/goal_status`: "가는 중: fire-1 (이름) 앞 (x, y)" → "도착: fire-1 앞" ·
"못 감: 까닭"(물체 이름·종류를 못 알아봄 · 물체 지도에 아직 없음 · 설 자리 없음 · 주행 목표 거절 등). 빈 글 = 하던 가기 취소. 확인 (2026-11-23, Webots `limo_fire_world` + 시뮬 정답 탐지 물체 지도): 탐사가 끝난 상태에서 "fire-2 로 가" → 1.7 s 뒤 출발(그 사이 회전 0°), 8 s 에 도착.

```bash
ros2 topic pub -1 /explore/goal std_msgs/msg/String "{data: '소화기로 가'}"   # 물체 이름(fire-1) · 클래스 낱말 · 클래스 이름. 빈 글 = 지시 지움
ros2 topic echo /explore/goal_status        # 고른 물체 · 가는 중 · 도착 · 못 감
```

### 실패 상황

| 상황 | 하는 일 | 확인 |
|---|---|---|
| 리모컨 상태가 안 옴 | best effort 구독(RELIABLE 발행자와 맞음), 나이는 steady 시계, 발행자가 있는데 `rc_resubscribe_s` 못 받으면 구독을 새로 만듦, 켜기 거절 · /explore/status 에 나이 · 받은 수 · 발행자 수 | `colcon test --packages-select limo_fire_explore` (test_rc_watch: 다시 구독 판단 · RELIABLE/BEST_EFFORT 발행자 · 받는 노드 5 번 다시 만들기) |

### 깊이 카메라 층을 볼 것

깊이 카메라 장애물 층(env.yaml `camera_obstacles`, 걸음 0.1 s 마다 갱신 — `update_every_step`)은 후보·닫힘에서 막힌 곳을 뺀다. 층 전용 촘촘한 깊이 격자(`layer_grid`)는 시뮬에서 끝 무렵 길이 더 막혀 기본 끔. 실물 깊이가 시뮬 모델과 다르면(정렬 꺼짐·카메라 숙임 바뀜)
바닥이 장애물로 찍혀 후보가 사라지고 **아직 안 본 곳이 있는데 "탐사 끝"** 이 난다 (옛 `explore_rl` 노드로 1103 녹화에서 확인 — 정렬 끈 깊이는 33 s 에 거짓 닫힘).
의심되면 `camera_layer: false` 로 끈다.

### 깊이 카메라 숙임 (2026-11-20 실물 — 제자리 회전 · '대충 다 앎' 끝)

증상: 켜자마자 `목표 칸 -1 (목표 없음) · 명령 v 0.00 ω 1.80`(제자리 회전)이 이어지다 `끝: 대충 다 앎 (후보 0 …)`. 원인은 카메라 마운트(손 고정)가
설정(env.yaml `body.camera_pitch` 5.2°)보다 2° 더 숙여져 있던 것(바닥 면 실측 7.2°) — 그러면 0.9 m 밖 바닥이 띠 아래 끝(3 cm)보다 높게 계산돼
깊이 층에 **로봇을 둘러싼 장애물 고리**로 찍히고, 갈 수 있는 칸이 로봇 곁에 갇혀 지도 닫힘 → 후보 0 → 제자리 회전 → 1.5 s 뒤 '대충 다 앎' (env.yaml rough_done_wait — 2026-11-24 전 5 s).
녹화 `app_1120_1842` 를 다시 돌리면 설정 0.0902 에서 3 s 째 닫힘·후보 0 (노드 로그와 같은 8.0 s 에 끝), 0.1250 에서는 닫힘 없이 후보 6~8 개
(근거·그림 `limo_upper_keep/reports/real_spin.md`). 그래서 env.yaml 숙임을 0.1250 으로 다시 맞췄다(시뮬도 같은 값).

- **장마다 바닥 맞춤 (2026-11-24, `floor_track*`)**: 깊이 층 · 닿음은 그 장의 바닥 면으로 잰 숙임 · 높이를 씀 (설정에서 3° · 3 cm 안이고 바닥 점 300 개 · 잔차 8 mm 안일 때만,
  아니면 설정 값). 실물 숙임이 장마다 5.8 ~ 8.7° (p5 ~ p95, 녹화 run_1123) 로 흔들려 1.5 ~ 2.5 m 바닥이 헛표시로 찍히던 것. `/explore/status` 에 `바닥 맞춤 n/m 걸음 숙임 …`.
  `low_explore_replay <녹화> --floor-track 0.05 --layer-stat` 로 녹화에서 견줌.
- **깊이 닿음은 최근 표시만 (2026-11-24, `con_cam_age_s` 3 s)**: 2026-11-24 실물에서 21 s 전 2.3 m 밖에서 돌며 찍힌 헛표시가 범퍼 앞 칸에 남아 '닿음 (신호 2: 깊이)' 로 섰음
  (그때 라이다 앞 0.41 m 까지 빔 · 카메라 영상도 빈 바닥). 경로 계획 · 지역 계획기는 그 표시를 그대로 피하고, 닿음 신호만 3 s 넘은 표시를 안 봄 (보고서 `limo_upper_keep/reports/explore_real_1124.md`).
- **노드가 스스로 잼**: 1 s 마다 깊이 영상 한 장의 바닥 점을 모아 숙임·높이를 맞추고(`train/explore/sim/include/cam_floor.h` — 녹화 도구와 같은 함수),
  설정과 `camera_pitch_check_deg`(1°) 넘게 다르면 경고 로그와 `/explore/status` 에 `깊이 카메라 숙임 실측 7.2° · 설정 5.2° …`. 켜기 전(idle)에도 잰다. 판단·명령은 안 바꾼다(설정 그대로 — 시뮬과 같은 값).
- **녹화로 재기**: `low_explore_replay <녹화> --floor-fit` → 숙임·높이·잔차와, 그 바닥이 녹화 설정으로는 몇 cm 로 보이는지(3 cm 넘으면 층에 찍힘).
  `--cam-pitch <rad>` 로 숙임만 바꿔 다시 돌리면 후보·닫힘이 어떻게 바뀌는지 본다 (`--upper cand` = 노드와 같은 위층).
- 경고가 나면: 마운트를 고치거나 `--floor-fit` 값으로 env.yaml `camera_pitch` 를 고치고(analysis/calibration.yaml `depth_pitch` 에 맞춤·확인 녹화), 노드를 다시 빌드·실행.
- 발사대(launcher_v5)는 카메라 시야에 없다: 축이 base_link 뒤 0.04 m · 총구가 앞 0.01 m 쯤이고 카메라는 앞 0.15 m 에서 앞을 봄. 녹화에서도 늘 같은 픽셀에 찍히는 점이 없다(`--depth-pix`).

### 라이다 자기 몸 점 (2026-11-20 실물 1839 — 켜자마자 47 s 섬)

증상: 켜자마자 명령 `v 0.00 ω 0.00` 이 이어지고 닿음·끝 알림이 없음 (`/explore/status` 아래층 분류 13 = 충돌 검사 막힘). 녹화 `app_1120_1839` 를 보면
라이다 장 476 장 중 470 장에 **오른쪽 앞 회로선 점**(라이다 방위 −50° ~ −38°, 8.7 ~ 9.0 cm — 몸통 앞 변 밖 1 ~ 14 mm)이 같은 자리로 찍혔다(로봇이 안 움직였는데 거리 흔들림 2 mm).
그 점이 지도 칸(5 cm)으로 발자국에 겹쳐 충돌 검사가 475 / 476 걸음 막고, 회전도 두 쪽 다 막혀(점이 회전 반경 안) 물러나기 없는 아래층은 설 수밖에 없었다.
라이다 닿음(몸통 1 cm)은 그때 닿음 마스크(70)에 없어 알림도 없었다 — 1831 · 1837(마스크 71)은 같은 선 때문에 걸음 1 에 '닿음' 으로 멈춤. 깊이 층은 1 m 안에 아무것도 안 찍혀 원인이 아님.
몸에 붙은 것은 로봇과 같이 움직이므로 어디로 가도 안 빠져나온다 — 장애물에서 빼야 한다.

- **bringup** `config/scan_self_filter.yaml` (laser_filters 상자 — 발자국 + 그 선 자리)가 `/scan_raw → /scan` 에서 먼저 지운다 (이 녹화 뒤에 넣음, 1842 부터). 상자는 손으로 잰 자리라 선이 옮기면 다시 샌다.
- **노드** (`scan_self*`, `include/limo_fire_explore/scan_self.h`): 몸통 안 점은 늘 빼고, 켠 뒤 로봇이 아직 안 움직인 동안(1 s · 2° · 2 cm) 몸통에서 2 cm 안 점을
  자기 몸으로 외워(몸 좌표) 판 끝까지 뺀다. 외운 점이 6 cm 넘게 퍼지면(벽·큰 물체에 붙여 켬) 안 외운다. 외웠으면 경고 한 줄과 `/explore/status` 에
  `라이다 자기 몸 점 뺌 …` — 실제 물체를 외웠으면 치우고 다시 켤 것 (세상에 붙은 것이면 로봇이 돌 때 외운 자리를 벗어나 다시 장애물로 보임).
  라이다 닿음(1 cm)과 같은 띠라 켤 때 몸에 닿아 있던 물체는 닿음으로 못 잡는다 — 켜기 전 곁을 비우는 것(점검표)에 기댐.

### 녹화를 노드로 다시 돌리기 (`rec_to_bag` · `rec_diff`)

`low_explore_replay` 는 `RobotEnv` 만 돌려 노드 쪽(TF · 자세 매끈하게 · 오래 맞은 칸 빼기 · 자기 몸 점 · 판 다시 시작)을 안 지난다. 녹화(`record:=`)를 rosbag2 로 바꿔 노드에 그대로 물린다:

```bash
ros2 run limo_fire_explore rec_to_bag app_1120_1839.rec out/          # → out/ep1 … (판마다), 깊이 합성 재현도 · 자세 float 일치를 적음
ros2 launch limo_fire_explore app.launch.xml dry_run:=false require_rc:=false record:=again.rec params_override:=p.yaml
#   p.yaml: use_sim_time true · enabled true · env_rec <원 녹화> (그 녹화 머리의 설정으로) · con_mask/con_stall/con_acc −1 · cmd_vel_topic /rec_sink/cmd_vel
ros2 bag play out/ep1 --clock 100
ros2 run limo_fire_explore rec_diff app_1120_1839.rec again.rec --ep 1 --tsv steps.tsv   # 입력 · 명령이 걸음마다 같은지
```

- bag: `/scan` (`--scan-topic /scan_raw` 면 bringup 상자 거름을 같이 띄워 거침) · `/tf` (odom → base_link = 바퀴 · 자이로 적분, map → odom = 녹화 지도 자세 ∘ odom⁻¹ —
  `pose_smooth:=false` 면 노드 자세가 녹화와 float 까지 같음) · `/odom` · `/imu` · 깊이 16UC1 + camera_info (녹화에 원본이 없어 관측 'D' · 층 'L' 바이트에서 합성 —
  같은 다시 투영 함수로 되돌리면 녹화와 바이트가 같다). 시각은 걸음 간격(0.1 s)으로 다시 매김. `/tf_static` 은 안 담음 (노드는 안 씀 — 필요하면 `description.launch.xml use_sim_time:=true`).
- 열린 고리: 명령이 녹화와 갈라지면 로봇은 녹화대로(안) 움직여 '멈춤' 닿음이 생긴다 — 그 뒤를 보려면 `dry_run:=true` (멈춤 비트를 뺌).
