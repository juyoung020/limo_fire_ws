-- 지도 만들기(SLAM) 중에도 연기 모드를 켤 수 있게 하는 Cartographer 설정 (README "지도 만들기 중 연기 모드").
-- cartographer_2d.lua 그대로에 두 가지만 바꾼다:
--   publish_to_tf = false     : map → odom TF 를 내지 않는다. 그 TF 는 늘 smoke_mode 노드 하나가 낸다(TF 하나 = 발행 주체 하나) —
--                               평상시엔 아래 자세로 계산해서, 연기 모드에선 붙잡아서. 그래서 연기 모드로 넘어갈 때 TF 발행자가 바뀌지 않는다.
--   publish_tracked_pose = true: /tracked_pose (geometry_msgs/PoseStamped, map 에서 본 tracking_frame = imu_link) 를 낸다.
--                               smoke_slam_handover 노드가 이것을 base_link 자세로 바꿔 smoke_mode 에 넘긴다(저장 지도의 AMCL 자세 자리).
-- 두 이름은 cartographer_ros node_options.cc 가 읽는 키 (ROS 2 Humble 2.0.9002).
-- smoke_slam_handover 가 연기 모드에서 나올 때 start_trajectory 로 새 궤적을 시작할 때도 이 파일을 쓴다.
include "cartographer_2d.lua"

options.publish_to_tf = false
options.publish_tracked_pose = true

return options
