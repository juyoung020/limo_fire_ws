# 연기 모드 상태 (limo_fire_navigation smoke_mode 노드 → /smoke_mode/status, transient local, 바뀔 때 + 1 Hz)
std_msgs/Header header
bool active                 # 연기 모드 중
string localization         # 연기 속 위치 방식: "wall"(바퀴 + IMU + 초음파 벽 맞추기) · "hold"(바퀴 + IMU 만)
bool fallback               # wall 인데 벽 맞추기를 쉬는 중 (바퀴 + IMU 만으로 움직임)
string reason               # 쉬는 까닭 (사람이 읽는 글, 안 쉬면 빈 글)
uint32 added_cells          # 초음파로 찾아 저장 지도에 더한 칸 수 (/smoke_mode/map, 연기 모드에서 나와도 유지)
bool entry_uncertain        # 들어갈 때 진입 전 자세 검사가 떨어지고 최근 통과 자세도 없어 시작 자세가 불확실함 (사람이 /initialpose 로 고치면 false)
string entry_note           # 진입 전 자세 검사 결과 한 줄 (연기 모드 중에만, 사람이 읽는 글)
bool localizing             # 제자리 한 바퀴로 시작 자세를 찾는 중 (돌기 + 계산). true 동안 Nav2 목표를 보내지 말 것 — 둘이 같이 /cmd_vel 을 내면 한 바퀴가 깨진다
