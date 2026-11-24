# limo_fire_recorder — 녹화 노드 (C++)

"뷰어로 다 시킬 수 있어야 한다. 녹화도." — 운용 화면(limo_fire_viewer) 위 띠의 **⏺ 녹화** 단추 하나로 시작·멈춤(확인 창 없음).
`real.launch.xml`·`sim.launch.xml` 이 늘 띄워 두고(`recorder:=false` 로 끔), 녹화는 단추를 누를 때만 한다.

| | |
|---|---|
| 노드 | `/recorder` (녹화하는 안쪽 노드 `/recorder_bag`) |
| 서비스 | `/recorder/record` — `limo_fire_msgs/srv/Record`: `start` true = 시작, false = 멈춤 · `label` = 이름 끝 말(뷰어가 지금 모드 `patrol`·`explore`·`aim`·`smoke`) |
| 상태 | `/recorder/status` — `limo_fire_msgs/msg/RecorderStatus` (transient_local, 1 s 마다): 녹화 중·폴더·경과·크기·남은 디스크·구독 수/담으라 한 수·빠진 토픽·경고 |
| 설정 | `config/recorder.yaml` — 폴더·저장 형식·토픽 묶음·깊이 원본(기본 끔)·디스크 하한·한 녹화 한도 |
| 이름 | `~/limo_bags/MMDD_HHMM_<모드>` (있으면 `_2`, `_3` …) |

```bash
ros2 launch limo_fire_recorder recorder.launch.xml [use_sim_time:=true]
ros2 service call /recorder/record limo_fire_msgs/srv/Record "{start: true, label: explore}"   # 뷰어 단추와 같음
ros2 service call /recorder/record limo_fire_msgs/srv/Record "{start: false}"
ros2 topic echo /recorder/status
```

## 어떻게

- 녹화는 `ros2 bag record` 와 같은 코드 — `rosbag2_transport::Recorder`(ros2bag 의 record 동사가 rosbag2_py 를 거쳐 부르는 것, Humble 0.15)를
  이 프로세스 안에서 돌린다. `ros2 bag record` 자식 프로세스를 PID 로 다루는 길은 SIGINT·출력 글("Subscribed to topic") 해석에 기대야 해서 고르지 않았다.
  멈춤은 `Recorder::stop()` — 구독을 멈추고 writer 를 닫아 `metadata.yaml`(토픽별 메시지 수)을 쓴다. 노드가 꺼질 때(Ctrl-C·launch 끝)도 같은 길로 닫는다.
  (writer 의 `close()` 를 한 번 더 부르면 비운 토픽 목록으로 metadata 를 다시 써 메시지 수가 0 이 된다 — rosbag2 0.15 `SequentialWriter::close`. 부르지 않는다.)
- 토픽은 설정의 **이름 그대로** 준다. 2026-11 실물에서 `ros2 bag record -e <정규식> <토픽들>` 로 줬더니 Humble 에서 아무 토픽도 구독하지 않고 24 KB 빈 녹화가 됐다.
  없는 토픽(안 띄운 노드)은 0.1 s 마다 찾다가 나오면 그때 구독한다.
- 실제로 구독했는지는 ROS 그래프로 센다: 토픽마다 구독자 목록에 `/recorder_bag` 이 있나. 상태의 `topics_subscribed`/`topics_requested`·`missing_topics`.
- 경고 (`warning`, 뷰어 위 띠에 주황): 시작 3 s(`grace_s`) 뒤에도 **구독 0** → "빈 녹화가 됨", 녹화 폴더 크기가 10 s(`stall_s`) 넘게 **안 늘면** → "메시지가 안 옴".
  크기로 보려고 녹화기 메모리 캐시는 0(받는 대로 씀, `max_cache_mb`) — `ros2 bag` 기본 100 MiB 캐시면 찰 때까지 파일이 안 커진다.
- 자동 멈춤: 남은 디스크가 `min_free_gb`(3 GB) 아래 → 시작 거절·녹화 중이면 멈춤, 한 녹화가 `max_size_gb`(10 GB)에 닿으면 멈춤. 까닭은 `warning` 에 남는다.
- 키보드(스페이스 = 멈춤/이어 가기)는 끔 — 노드가 stdin 을 `/dev/null` 로 돌려 launch 터미널을 잡지 않는다.

`bringup/launch/record.launch.xml`(이름을 주고 터미널에서 녹화, 시뮬=현실 맞추기 묶음)은 그대로 둔다 — 이 노드는 운용 중 화면에서 켜고 끄는 녹화.

## 확인 (2026-11-24, 이 PC Humble rosbag2 0.15.17)

- `colcon test`: `test_recorder_logic` (이름·`_2` 붙이기·폴더 크기·디스크/크기 자동 멈춤·구독 0/크기 안 늘어남 경고는 시작 3 s 뒤부터).
- 노드 단독: `/cmd_vel` 20 Hz 를 내며 서비스로 시작 → 상태 구독 1/39·크기 늚 → 멈춤 → `ros2 bag info` 메시지 132 개, 녹화 중 SIGINT 로 끝내도 metadata.yaml·메시지 83 개.
- 디스크·크기: `min_free_gb` 를 남은 공간보다 크게 → 시작 거절(까닭 한 줄), `max_size_gb` 50 KB → 13 s 뒤 자동 멈춤·metadata.yaml.
- Webots `sim.launch.xml slam:=true`(Xvfb) + 뷰어(실제 X11 터치 장치로 누름): 탐사 시작 → **⏺ 녹화** → 위 띠 `● 00:20 · 5 MB · 남은 248.5 GB · 구독 29/39`, 단추 빨간 **■ 녹화 멈춤** →
  누름 → `~/limo_bags/1124_2231_explore` 52 s · 8.3 MB, `ros2 bag info` 메시지 1493 개(/scan·/tf·/odom·/imu·/map·카메라·탐사 토픽들, 시뮬에 없는 초음파·발사대 토픽은 빠짐).
  녹화 중 녹화 노드 CPU 약 1 %.
