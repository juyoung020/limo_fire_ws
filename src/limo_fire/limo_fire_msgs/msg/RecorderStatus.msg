# 녹화 노드(limo_fire_recorder /recorder) 상태 — ~/status (transient_local), status_period_s 마다
bool recording            # 지금 녹화 중
string path               # 녹화 중이면 그 폴더, 아니면 마지막으로 끝낸 녹화 폴더 (없으면 빈 글)
string label              # 이름 끝에 붙인 말 (뷰어 모드 등)
float64 elapsed_s         # 녹화 시작 뒤 지난 초 (안 할 때 0)
uint64 size_bytes         # 녹화 폴더 크기
uint64 free_bytes         # 녹화 폴더가 있는 디스크의 남은 공간
uint64 min_free_bytes     # 이보다 남은 공간이 적으면 시작 안 함·자동 멈춤
uint64 max_size_bytes     # 한 녹화가 이만큼 크면 자동 멈춤 (0 = 한도 없음)
uint32 topics_requested   # 설정에서 담으라고 한 토픽 수
uint32 topics_subscribed  # 녹화기가 실제로 구독한 토픽 수 (ROS 그래프로 셈)
string[] missing_topics   # 담으라고 했는데 구독 못 한 토픽 (아직 안 나옴·이름 틀림)
string warning            # 비면 정상. 구독 0·크기 안 늘어남·디스크 부족·크기 한도 자동 멈춤 등 한 줄
string message            # 마지막 일 한 줄 (시작함·멈춤 — metadata.yaml 확인 등)
