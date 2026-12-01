#!/bin/bash
# 12-01 IMU 더 셈 측정: spin.sh <속도 rad/s> <이름>  → ~/limo_bags/MMDD_HHMM_imu<속도>_<이름>
# record_spin360.sh(이예찬) 와 같은 토픽, 속도만 인자로
source ~/limo_fire_ws/env.sh >/dev/null 2>&1
source ~/limo_fire_ws_lyc/install/local_setup.bash
N=$(date +%m%d_%H%M%S)_imu${1}_${2:-p}
ros2 bag record -s sqlite3 -o ~/limo_bags/$N /scan /ultrasonic/front_left /ultrasonic/front_right /imu /odom /odometry/filtered /limo_status /rc_state /motor_states /wheel_odometry /cmd_vel /tf /tf_static /joint_states /map > ~/imu_1201/rec_$N.log 2>&1 < /dev/null &
REC=$!
sleep 4
timeout 90 ros2 run limo_fire_navigation spin_exact --ros-args -p angular_speed:=$1 2>&1 | grep -E "멈춤|돌|WARN|ERROR" | cut -c1-200
ros2 topic pub -t 5 -r 20 /cmd_vel geometry_msgs/msg/Twist "{}" >/dev/null 2>&1
sleep 2
kill -INT $REC
for i in $(seq 1 40); do kill -0 $REC 2>/dev/null || break; sleep 0.5; done
kill -0 $REC 2>/dev/null && echo "녹화가 안 끝남 (PID $REC)" || echo "녹화 끝: $N"
