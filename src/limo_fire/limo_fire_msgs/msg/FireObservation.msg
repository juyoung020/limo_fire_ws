# Fresh, non-visual control observation. Width is metric, not mask area.
std_msgs/Header header
string id
geometry_msgs/Point position
bool position_valid
float64 width_m
bool size_valid
float64 confidence
# 표적 정면 방향 (object_map facing_classes — 겉보기 폭으로 맞춘 판 법선, 지도 yaw rad, 표적 → 정면 쪽). 판 표적에서만, 못 맞추면 false
float64 facing_yaw
bool facing_valid
