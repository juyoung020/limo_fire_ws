# 2026-12-02 발사 다음 단계 — 실험 절차서 · 기록표 · 명령어

12-17 라이브 데모 전에 할 순서: **분산 10 발 → 괄호 사격(거리 찾기) → 고정 20 발(기준) → 탄착 피드백(ARCHER)**, 그리고 따로 **표적 정면 찾기**와 **진짜 불 거리** 시험.
앞 세 단계의 판정 규칙·신뢰 하한 표는 [11-27 준비 문서](../launcher-aim-20261127/README.md) 4 절을 그대로 쓴다. 여기서는 새로 더한 것과 실제로 칠 명령만 적는다.

이 문서를 쓰는 동안 로봇을 움직이거나 장전·발사하지 않았다. 코드는 브랜치 `next-aim-20261202` (main `c096e00b` 위)에서 만들어 12-02 main 에 합쳤다. 로봇 따로 작업공간에서 빌드·시험은 통과했고 **실물 실행은 아직**이다 (아래 7 절).

## 0. 이번 브랜치에서 바뀐 것

| 무엇 | 어디 | 기본값 | 쓰는 단계 |
|---|---|---|---|
| 뷰어 시험 단계 **분산 10 발** — 좌우·앞뒤 탄착 평균과 표준편차(cm), 좌우 sd 가 과녁 반폭 3.5 cm 를 넘으면 "기구부터" | `limo_fire_viewer` `shots.rs spread` · 발사 칸 | — | A |
| 뷰어 시험 단계 **ARCHER** — 최근 ARCHER 발 5 개의 (보정 각, 좌우 탄착 각)·(정지 거리, 앞뒤 탄착)으로 각각 1 차 회귀해 오차 0 이 되는 값을 추천. 자료가 모자라거나 기울기가 이상하면 기울기 −1 가정으로 한 번에 다 고침. 한 번에 ±1° · ±0.05 m | `shots.rs archer_next` · "칸에 넣기" → "적용" | — | D |
| **표적 정면 찾기** — 물체 지도가 불(과녁 판)의 겉보기 폭(상자 폭 × 거리 / fx)을 본 방향과 모아 `W·|cos(ψ−φ)| + T·|sin(ψ−φ)|` 에 맞춰 판 정면 φ 를 냄 | `limo_fire_perception target_facing.hpp` · object_map `facing_classes` | **끔** | E |
| 조준 노드 **정면부터** — 정면을 알면 후보 고리(0, ±15, ±30, ±60°)를 정면 쪽 기준으로 돌림. 정면이 지금 방향에서 90° 넘게 돌아가 있으면 지금처럼 | `approach_aim` `prefer_target_front` · `front_max_turn_deg` | **끔** | E |
| **진짜 불 거리** (`fire=flame`) — 불꽃 픽셀 깊이가 50 % 넘게 있으면 그대로, 아니면 마스크 바로 아래 띠(불이 붙은 물체·받침) 깊이, 그것도 없으면 바닥 광선. 뷰어 영상의 거리 글에 `(밑동)`·`(바닥)` 이 붙음 | `object_depth.hpp flame_depth` · `config/real_fire.yaml` | **끔** (과녁 판은 지금 방법) | F |
| 메시지 필드 | `FireObservation.facing_yaw/facing_valid` · `AimMetrics.facing_valid/front_offset_deg/prefer_target_front` | — | — |
| `perception.launch.xml` 이 `params_override` 를 물체 지도에도 줌 (전에는 탐지기에만) | — | 기본 덮어쓰기 = yolo_fire.yaml 그대로라 바뀌는 값 없음 | E · F |

기본값을 모두 꺼 두어 덮어쓰기 파일·설정을 주지 않으면 지금 동작과 같다.

## 1. 시작 전 정할 것 (사용자)

1. **명중 기준**: 접촉인지, 넘어짐(45° 0.2 초)인지 — [정할 것]. 기록표에는 둘 다 적는다.
2. **발사 기구**: 분산 10 발을 옛 기구 그대로 할지, 좌우 대칭으로 다시 만든 뒤 할지 — 대칭 기구를 만든다면 A 를 **새 기구로 한 번 더** 한다(기구가 바뀌면 B~D 를 다시).
3. **로봇 빌드 기준**: 로봇 `~/limo_fire_ws` 는 11-27 에 main 보다 로컬 커밋 1 개 앞·7 개 뒤였다. 이 브랜치를 어디에 받아 빌드할지 (같은 체크아웃 / 따로 `~/limo_fire_ws_next`).
4. **진짜 불 사용 허가**: 실험실에서 불을 피워도 되는지 (11-02 면담에서 물을 안전 문제로 중단함 — ADR-0001). 허가 전에는 F 를 하지 않는다.
5. **과녁 판 치수**: 정면 폭·두께를 줄자로 재서 `config/target_front.yaml` 에 넣는다 (지금 0 = 모름).

## 2. 공통 명령

로봇(WeGo) — 빌드 (정한 체크아웃에서, 바뀐 패키지만):
```bash
source ~/limo_fire_ws/env.sh
colcon build --packages-select limo_fire_msgs limo_fire_perception limo_fire_hardware
colcon test --packages-select limo_fire_perception limo_fire_hardware && colcon test-result --verbose
```

로봇 — 띄우기 (실측 조준 설정 `~/launcher_aim_measured.yaml`, 움직임·자동 발사 켬, 뷰어는 PC):
```bash
source ~/limo_fire_ws/env.sh   # main 551fccf7 부터 이 판 (로봇 ~/limo_fire_ws 를 main 으로 올려 둠 — 7 절). ~/limo_fire_ws_next 는 겹쳐 부르지 않는다(옛 사본이 새 빌드를 가림)
export FASTRTPS_DEFAULT_PROFILES_FILE=$HOME/limo_fire_ws/src/limo_fire/limo_fire_bringup/config/fastdds.xml
ros2 launch limo_fire_bringup real.launch.xml viewer:=false slam:=false map:=<그날 지도 yaml> \
  aim_config:=$HOME/launcher_aim_measured.yaml aim_motion:=true aim_drive_verified:=true aim_auto_fire:=true
```
E 단계는 끝에 `perception_override:=$(ros2 pkg prefix limo_fire_perception)/share/limo_fire_perception/config/target_front.yaml`,
F 단계는 `.../config/real_fire.yaml` 를 더한다(한 번에 하나).

로봇 — 발사대 터미널 (다른 창, 장전·재장전 확인 `r` 은 여기서만):
```bash
ros2 run limo_fire_hardware launcher_terminal --log /home/wego/launcher-commands.jsonl
```

PC — 통합 뷰어 (발사 칸에서 단계 고르기·결과 넣기·보정 각·정지 거리 적용).
**처음 한 번: PC 도 main(551fccf7 이후)으로 올려 `limo_fire_msgs` · `limo_fire_viewer` 를 다시 빌드** — `FireObservation` · `AimMetrics` 에 필드가 늘어 옛 메시지로 빌드한 뷰어는 로봇의 조준 상태를 못 받는다(쏘기 전 점검·표적 정면 줄이 빔). 빌드가 `no field facing_valid` 로 멈추면 `build/limo_fire_viewer/cargo/colcon/build/r2r-*` · `r2r_msg_gen-*` · `r2r_actions-*` 와 같은 이름의 `.fingerprint/` 를 지우고 다시 빌드.
옛 녹화(11-26 · 11-28 bag)는 새 뷰어에서 조준 상태·불 위치가 안 나온다(옛 메시지가 짧음). 새 녹화는 괜찮다.
```bash
ros2 launch limo_fire_viewer viewer.launch.xml robot:=<로봇 테일스케일 IP>
```

시작할 때마다 확인 (뷰어 발사 칸 "쏘기 전 점검"이 모두 초록 + 아래 값):
```bash
ros2 param get /launcher/approach_aim aim_yaw_bias_deg
ros2 topic echo --once /launcher/approach_aim/metrics --field desired_distance_m
```
녹화는 단계마다 뷰어 **⏺ 녹화** (이름은 모드로 자동 — 기록표 `bag` 칸에 경로).

## 3. 단계와 판정

### A. 분산 10 발 (뷰어 단계 "분산 10 발", `spread10`)

같은 조건으로 흩어짐만 잰다. **거리·보정 각·공·전원·기구를 10 발 동안 바꾸지 않는다.**
1. 정지 거리 1.20 m, 보정 각 1.2° (지금 저장값) — 뷰어에서 확인.
2. 매 발: 조준 시작 → 쏨 → 뷰어에 좌우(cm, ◀ 왼쪽 / 오른쪽 ▶, 명중·넘어짐) → 앞뒤(짧음·넘어감 cm, 거리 맞음).
   **cm 재는 기준 (A~D 모두 같게)**: 좌우 = **과녁 가운데 세로선 → 공 자국 가운데**, 앞뒤 = **과녁 판 앞면 → 공 자국 가운데**. 과녁 가장자리에서 재지 않는다 — 가장자리 기준이면 좌우가 매번 반폭 3.5 cm 만큼 작게 적혀 분산이 틀리고 ARCHER 가 덜 고친다.
   명중은 좌우 0 cm 로 셈 — **명중이라도 탄착 자리를 영상으로 cm 까지 재면 더 정확**하니 기록표 메모에 적는다.
3. 유효 발사 10 발에서 멈춤. 뷰어 단계 줄: `분산 10 발: 좌우 평균 · sd | 앞뒤 평균 · sd`.

판정: **좌우 sd ≤ 3.5 cm(과녁 반폭)** → B 로. 넘으면 보정·ARCHER 로는 크게 안 오른다 → 기구(좌우 대칭·공 회전)를 먼저 고치고 A 를 다시.
좌우 평균이 0 에서 멀면(예: ±2 cm 넘게) 그만큼 보정 각이 틀린 것 — B 전에 뷰어 "추천 보정 각"을 한 번 적용해도 된다(적용했으면 기록).

### B. 괄호 사격 약 15 발 (`bracket`) — 거리 찾기

11-27 문서 4-2 그대로. 뷰어 "다음 거리 추천 → 거리 칸에 넣기 → 적용" (노드를 다시 켜지 않음). 1.20 m 에서 시작, 두 발씩, 넘어감 두 발이면 +0.10 m · 짧음 두 발이면 −0.10 m, 괄호가 잡히면 0.05 m.
끝: 명중이 난 거리 구간과 그 가운데 = C 의 거리.

### C. 고정 20 발 (`fixed20`) — 기준 명중률

B 에서 고른 거리·보정 각 고정, 유효 발사 20 발. 결과 = 뷰어 `명중 k/20 · 한쪽 하한 90 % · 95 %` (11-27 문서 4-3 표와 같은 값).

### D. ARCHER (`archer`) — 탄착 피드백

C 와 같은 거리·보정 각에서 시작해, 빗맞으면 뷰어가 추천한 값으로 다음 발을 고친다.
1. 쏘고 좌우·앞뒤 결과를 넣으면 단계 줄에 `다음 발: 보정 … · 거리 … — 좌우 회귀 n 발(기울기 …) / 기울기 −1 가정 …`.
2. **칸에 넣기 → 보정 각 "적용" · 정지 거리 "적용"** → 다음 조준. 적용한 값을 기록표 `적용한_…` 칸에.
3. 명중이고 앞뒤도 맞으면 그대로 쏜다.
4. 유효 발사 20 발까지 — C 와 같은 판정·분모로 명중 k/20 을 비교.

읽는 법: 회귀 기울기가 −1 근처면 "보정 각 1° = 탄착 1°" 가 실물에서도 맞는 것. 기울기 이상·−1 가정이 자주 나오면 흩어짐이 회귀를 덮는 것 — A 의 sd 를 같이 적는다.
이 방식은 Kormushev 2013 ARCHER(가까운 N 발의 조준값·2D 오차로 국소 선형 회귀)를 이 발사대에 맞게 **좌우·앞뒤 따로 1 차**로 줄인 것이다. 논문 재현이라고 쓰지 않는다.
(이전 "탄착 피드백" 단계 = 빗나간 양의 절반만 고침 — 비교용으로 남겨 둠. 시간이 되면 같은 20 발로 비교.)

### E. 표적 정면 찾기 (로봇 움직임 있음, 공 없음 — `aim_auto_fire:=false` 로 띄움)

준비: 과녁 판 폭·두께를 재서 `config/target_front.yaml` 에 넣고 다시 빌드(또는 설치 폴더 파일을 고침), 실측 조준 설정 복사본에 `prefer_target_front: true`.
1. **참 정면 재기**: 로봇을 판 정면(판에 수직인 테이프 선 위) 약 1.5 m 에 세우고
   `python3 log_fire_obs.py facing --n 1 --note 참정면 --csv front.csv` → `robot_view_deg` = 참 정면(지도 yaw). 기록표 `참정면_deg`.
2. 로봇을 정면에서 30° / 60° 비켜선 자리(약 1.5 m)로 옮긴다(리모컨).
3. 리모컨으로 판을 보며 천천히 옆으로 둘러본다 — **본 방향이 20° 넘게 퍼져야** 정면이 나온다(폭을 모르면 세 방향 넘게).
   뷰어 발사 칸 "표적 정면: 지금 방향에서 왼쪽/오른쪽으로 N° 돌아간 자리" 가 뜨면 멈춤.
4. `python3 log_fire_obs.py facing --true-deg <참정면> --n 20 --note "60도에서" --csv front.csv` → 오차.
5. **조준 시작**(공 없음) → 상태 글 `후보 1 … · 정면부터 (N°)` 확인, 어느 후보로 갔는지와 거기서 본 판 정면 차를 기록.
6. 판 각을 바꿔(0 / ±30 / ±60°) 반복. 판정(잠정): 정면 오차 ≤ 10°, 정면 후보가 막히지 않았으면 그 자리로 감.

안 될 때: "본 방향 퍼짐이 좁음"(더 둘러봄) · "답이 둘"(반대쪽에서도 봄) · "폭 변화가 판 모양과 안 맞음"(상자가 판보다 넓게 잡힘 — 폭 값을 YOLO 상자 기준으로 다시 재거나 `facing_max_rms_frac` 을 기록 후 조정).
`ros2 topic echo /perception/objects --field detections` 의 불 항목 `results[0].pose.covariance[30:34]` = 맞음 · 정면 yaw(rad) · 잔차 · 맞춘 폭.

### F. 진짜 불 거리 (허가 뒤에만 — 로봇 안 움직임, 공 없음)

안전: 소화기·젖은 수건을 옆에, 불은 사람이 늘 지켜봄, 로봇·배선에서 30 cm 넘게, 실험이 끝나면 바로 끔. [허가·조건은 교수님 확인]
1. `real_fire.yaml` 덮어쓰기로 띄움 (`aim_motion:=false`).
2. 불(촛불 등)을 카메라 정면에 줄자로 0.8 / 1.0 / 1.2 / 1.5 / 2.0 m (카메라 앞면 → 불 밑동), **바닥**에 한 번, **받침(상자) 위**에 한 번.
3. 자리마다 `python3 log_fire_obs.py depth --true-m 1.20 --note "촛불 바닥" --n 30 --csv fire_distance.csv`.
4. 뷰어 영상 거리 글의 `(밑동)` · `(바닥)` 과 CSV 출처 칸이 같은지 본다.

판정(잠정): 1.2 m 에서 가운데 거리 오차 ≤ 0.05 m(조준 거리 허용과 같음). 받침 위 불에서 출처가 `바닥` 으로 나오면 띠가 비어 있는 것 — 메모.
비교용으로 같은 자리를 덮어쓰기 없이(지금 방법 = 불꽃 깊이만) 한 번 더 재면 "지금 방법이 진짜 불에서 몇 장을 버리는지"가 나온다(`n_got`).

## 4. 기록표

| 파일 | 단계 |
|---|---|
| [shots_template.csv](shots_template.csv) | A~D 매 발 (11-27 표 + 뷰어 추천값·적용값 칸). 탄착 좌우는 **왼쪽 +** (뷰어 `shots.jsonl` `miss_left_cm` 과 같게 — 11-27 표는 오른쪽 + 였음) |
| [front_template.csv](front_template.csv) | E |
| [fire_distance_template.csv](fire_distance_template.csv) | F |
| `~/launcher_shots/shots.jsonl` | 뷰어가 자동으로 (단계·거리·보정 각·결과) — 기록표와 대조 |
| [log_fire_obs.py](log_fire_obs.py) | E·F 자동 요약 (받은 장 수·가운데 값·오차·출처) |

## 5. 12-17 까지 (제안 — 기한·담당은 팀이 정함)

| 할 일 | 끝 기준 |
|---|---|
| A 분산 10 발 | sd 숫자 · 기구 고칠지 결정 |
| (필요하면) 대칭 발사기 → A 다시 | sd ≤ 3.5 cm |
| B 괄호 · C 고정 20 발 | 거리 · 명중 k/20 · 하한 |
| D ARCHER 20 발 | C 와 비교한 k/20 |
| E 정면 찾기 | 판 각 3 개 이상에서 오차 표 |
| F 진짜 불 거리 (허가 시) | 거리 5 곳 × 바닥/받침 오차 표 |

## 6. 아직 모르는 것

- 겉보기 폭은 YOLO 상자 폭이라 불꽃 그림 모양·탐지 흔들림만큼 틀린다 — 실물 잔차가 얼마인지 모름(합성 시험만, 잡음 1 mm).
- 판이 아닌 진짜 불에는 정면이 없다 — `facing_classes` 는 과녁 판 시험에서만 켠다.
- flame 방법의 띠·바닥 광선이 진짜 불에서 맞는지는 F 전에는 모름. 불꽃이 깊이 카메라 적외선을 얼마나 망가뜨리는지도 모름.
- ARCHER 회귀는 흩어짐이 크면 기울기가 흔들린다 — A 의 sd 가 먼저.

## 7. 확인한 것 (2026-12-02)

**로봇(WeGo, Humble) 빌드·시험** — 기존 `~/limo_fire_ws` 는 건드리지 않고 따로 만든 `~/limo_fire_ws_next` 에 바뀐 네 패키지만 (기존 작업공간 위에 겹쳐) 빌드. 뷰어 cargo 캐시는 기존 것을 하드링크로 복사(디스크 3.9 → 3.5 GB 남음). 로봇은 움직이지 않았고 다른 ROS 노드는 돌고 있지 않았다. 시험은 `ROS_DOMAIN_ID=88`.

| 패키지 | 결과 |
|---|---|
| 빌드 `limo_fire_msgs · limo_fire_perception · limo_fire_hardware · limo_fire_viewer` | 통과, 경고 없음 (처음 `MaskScan` 초기화 경고 → `sc{}` 로 고침) |
| `test_target_facing` (새) | 8 / 8 |
| `test_object_depth` | 10 / 10 |
| `test_aim_geometry` (정면부터 새 1 개 포함) | 27 / 27 |
| `test_approach_aim_ros` (가짜 로봇과 맞물림) | 21 / 21 |
| 뷰어 `cargo test` (분산·ARCHER 새 4 개 포함) | 30 / 30 — 처음 ARCHER 첫 발 시험 1 개가 실패: 넣은 2.1 cm(1.0025°)가 한 번 한도 1° 에 잘림 → 시험 입력을 1.8 cm 로 고침(코드는 그대로) |
| 합계 (colcon test-result) | 78 시험, 실패 0 |

**아직 못 한 것**: 실물에서 띄우기(뷰어 화면 눈으로 보기 · 정면 찾기 · 진짜 불) — 3 절 E·F 와 A~D 는 사용자가 실험할 때.

**main 으로 올린 뒤**: 로봇 실행 작업공간 `~/limo_fire_ws` 를 main `551fccf7` 로 올려 전체 다시 빌드·시험(78 통과, 실패 0). 이제 `source ~/limo_fire_ws/env.sh` 만 하고 2 절 명령. `~/limo_fire_ws_next` 는 남아 있지만 쓰지 않는다(겹쳐 부르면 뒤에 main 을 고쳐도 옛 사본이 이김). 뷰어 PC 는 2 절대로 다시 빌드해야 한다.
