# real_calib — 실물 측정 → 시뮬 파라미터 후보

ROS 없이 빌드되는 C++ 도구. 측정 csv 를 읽어 후보를 보여 줄 뿐 설정 파일은 고치지 않는다 — 후보는 날짜·녹화 이름과 함께 config 주석에 옮긴다
([real_robot_checklist.md](../../docs/real_robot_checklist.md) §3). 맞추기(fit)와 확인(validate) 측정은 나눈다(`train/explore/sim/analysis/calibration.yaml`).

```bash
cmake -S tools/real_calib -B /tmp/real_calib_build && cmake --build /tmp/real_calib_build && ctest --test-dir /tmp/real_calib_build
/tmp/real_calib_build/real_calib echo  echo.csv  [--max-angle 10]
/tmp/real_calib_build/real_calib slip  slip.csv
/tmp/real_calib_build/real_calib drift imu.csv
/tmp/real_calib_build/real_calib range left_fit.csv --validate left_val.csv [--scale 1 --offset 0]
/tmp/real_calib_build/real_calib motion motion.csv [--tape 1.0] [--scale 1 --ang-scale 1]   # motion_export 출력
```

| 모드 | csv 열 | 나오는 것 | 비교할 시뮬 가정 |
|---|---|---|---|
| `echo` | `angle_deg,true_m,range_m[,material]` (range 가 비었거나 inf·nan·0 이면 메아리 없음) | 각도별 메아리 비율·편향·σ, 항상 메아리인 마지막 각도, 거의 없어지는 첫 각도, 정면 거리 잡음 | `hard` 22.5° · `soft` 25~55° · 잡음 1 % |
| `slip` | `true_m,odom_m` (줄자 이동, `/odom` 이동) | 비율 평균·σ | 실제 이동 ×1.03 |
| `drift` | `t_s,yaw_deg` | IMU yaw 드리프트 °/min, 직선 벗어남 | `wall.q_yaw`, `drift.yaw_per_rad` |
| `range` | `true_m,range_m` (센서 하나에 파일 하나, 메아리 없음은 셈) | 참 = a·잰 값 + b 최소제곱, 거리별 오차 전·후, `--validate` 확인 측정 RMS 판정, `--scale/--offset` 측정 때 걸린 값 위에 이음 | 다리 `ultrasonic.scale`·`offset_m` ([esp32_bridge README](../../src/limo_fire/limo_fire_esp32_bridge/README.md)) |
| `motion` | `limo_fire_sim` `motion_export` 표 그대로(머리글 이름으로 열 찾음) | 움직인 구간마다 바퀴·IMU·라이다 이동량, 직진(줄자 `--tape`·라이다) / 바퀴 · 회전 IMU·라이다 / 바퀴 배율, 30 s 넘게 선 구간 IMU 드리프트 | 드라이버 `odom_linear_scale`·`odom_angular_scale` (`limo_base.yaml`), 시뮬 ×1.03 |

시험(`test_real_calib`)은 만든 자료로 알려진 답을 확인한다(메아리 모양·잡음·비율·360° 넘김·직선 보정과 이음·움직인 구간 나누기·정지 드리프트·열 순서 섞임). `echo`·`slip`·`drift`·`range` 는 실물 자료로 아직 안 돌려 봤다.

`motion` 실물 확인 (2026-11-23, 녹화 `1103_M_cmd1` — 보정용 녹화가 아니라 흐름 확인만): 움직인 구간 10 개 중 직진 3·제자리 회전 4 를 골라
라이다 / 바퀴 직진 0.986 (σ 0.021), IMU / 바퀴 회전 0.989 (σ 0.018), 라이다 / 바퀴 회전 0.976. 구간이 0.3~0.5 m 로 짧고 줄자가 없어 **설정에 옮길 값이 아니다**.
정지 162 s 의 IMU yaw 드리프트가 0.000 °/min 로 나왔다 — 섀시 IMU 가 서 있을 때 yaw 를 묶는 것으로 보인다(확인 안 함). 정지 드리프트보다 주행 중 회전 비교가 더 쓸모 있을 수 있다.
