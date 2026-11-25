# 참고 자료·출처 (v6 안장, 2026-11-25)

## 짝 하드웨어 치수
| 대상 | 값 | 출처 |
|---|---|---|
| HLK-LD2450 | 보드 44.00 × 15.00, 아래 끝 뒷면 1.5 mm 소켓(높이 3.70·길이 6.00), 위 끝 뒷면 2×4 핀 자리(2.00 간격, 끝에서 3.00·5.00), 위·아래 방향(그림 6: 금색 네모 2×2 쪽이 위), 방위 ±60°·고도 ±35°, 덮개는 금속 금지 | `../datasheets/HLK-LD2450_manual_V1.00.pdf` 4.1 절·그림 3·4·6, 7 절 |
| GY-MCU90640 | 보드 15.5 × 25, 핀 8 개(VIN GND RX TX / SCL SDA B0 PS) | `../datasheets/GY-MCU90640_user_manual_v1.pdf` (구멍·렌즈 위치 치수는 없음 → 제품 사진 비례) |
| MLX90640 BAB(55°) | 렌즈 통 Ø9.30 ± 0.15 × 11.25 ± 0.30, 화소 32 열이 가로(기준 탭이 아래일 때) | `../datasheets/MLX90640-Datasheet-Melexis.pdf` 10.1 절 그림 3, 15.1 절 그림 27 (받은 곳: https://cdn.sparkfun.com/assets/3/1/c/6/f/MLX90640-Datasheet.pdf) |
| 깊이 카메라 Orbbec Dabai DC1 | 몸통 89.82 × 25.10 × 25.10 — **Dabai DCW·Dabai Pro 의 판매처 표기**(Hiwonder, OpenELAB; 웹 검색 요약으로 확인, 원문 쪽은 429 로 열지 못함). DC1 이 같은 몸통이라는 것은 추정이고 Orbbec 공식 도면은 찾지 못함. 화각·장착 위치는 `limo_fire_ws` `docs/hardware.md` 실측값 | https://hiwonder.com/products/dabai-dcw , https://openelab.io/products/orbbec-dabai-pro-3d-stereo-structured-light-depth-camera |
| 받침대(알루미늄 U 자, WeGo LIMO Pro) | 공식 CAD 없음. AgileX `limo_description` 메시는 옛 알약 카메라라 실물과 다름 → `camera_bracket_1125.jpg` 한 장의 비례(카메라 길이 89.82 를 자로 삼음)로 추정 | 사용자 사진 |
| M3 육각 구멍 머리 나사·나일론 너트 | 머리 Ø5.5 × 3.0, 너트 맞변 5.5·높이 4.0 | ISO 4762, DIN 985 규격값 |
| LIMO 몸체 | `limo_fire_ws/src/external/wego_limo_pro/limo_ros2/limo_description/meshes/limo_base.stl` (AgileX 공식 메시), 옛 카메라 조각을 뺌 | `make_scene.py` 가 그때그때 만듦(큰 파일이라 저장소에는 넣지 않음) |

## 남이 만든 모델 찾아본 것 (2026-11-25 웹 검색)
받침대 나사에 거는 형태는 없어서 새로 만들었다. 내려받아 쓴 파일은 없다.
- LD2450: Printables 887551 fixtSE(이미 `../ref/ld2450_fixtse`), 1514952(방향 조절 케이스), 962312(자석 케이스); MakerWorld 2106350(볼 조인트 상자), 1533144(ㄴ 자 받침), 1266572(모서리 받침) — 모두 벽·천장용 상자, ESP32 를 같이 넣는 형태
- MLX90640: Printables 1491501(2 인치 화면 열화상기 케이스), Adafruit PyBadge 열화상 케이스(M2.5 기둥 4 개, 다른 보드) — GY-MCU90640 전용은 못 찾음
- Orbbec Dabai·LIMO Pro 카메라 받침에 다는 센서 고정대: 찾지 못함
