# 젯슨 ~/spin_img_ws (main cbe11452 + --sonar-pose x,y,yaw) 에서 돌림. 출력은 ~/replay_1129/img
# 1) 지도 전체 찾기 — 정답 시작 자세 · 찾은 자세 좌표 (z3 는 한 번에 약 7 분이라 첫 번째만 받고 끔)
Y=~/spin_img_ws/src/limo_fire/limo_fire_navigation/config/smoke_mode.yaml
B=~/spin_img_ws/build/limo_fire_navigation/smoke_replay
$B ~/limo_bags/1127_2058_sonar_spin360     --params $Y --spin-global > z1_global.txt
$B ~/limo_bags/1127_2107_spin360_z2_wide   --params $Y --spin-global > z2_global.txt
stdbuf -oL $B ~/limo_bags/1127_2112_spin360_z3 --params $Y --spin-global > z3_global.txt
$B ~/limo_bags/1127_2118_spin360_z4        --params $Y --spin-global > z4_global.txt
$B ~/limo_bags/1127_2049_sonar_spin_design --params $Y --spin-global > d2049_global.txt
# 2) 그림 — 같은 돌기 구간을 정답 시작 자세 · 찾은 자세로 (run_img.sh 이름 녹화 창 정답 찾은것)
img() { $B ~/limo_bags/$2 --params $Y --sonar-map $1_lidar --sonar-window $3 --sonar-pose $4 --sonar-crop 2.5 > $1_lidar.txt
        $B ~/limo_bags/$2 --params $Y --sonar-map $1_sonar --sonar-window $3 --sonar-pose $5 --sonar-crop 2.5 > $1_sonar.txt; }
img z1 1127_2058_sonar_spin360   6.70,30.53 1.852,1.256,103.8   5.895,4.585,27.3
img z2 1127_2107_spin360_z2_wide 3.50,26.89 3.121,-4.345,-49.8  -0.005,-1.625,-137.1
img z3 1127_2112_spin360_z3      6.55,30.22 4.816,-0.988,43.2   5.555,-3.565,-45.4
img z4 1127_2118_spin360_z4      6.67,30.51 9.542,0.309,47.5    3.045,-6.315,-43.0
# 3) 나란히 붙이기 (PC, ffmpeg): <이름>_lidar_fov15.png | <이름>_sonar_fov15.png → <이름>_pair.png, 위에 제목 띠
# 4) 메아리 분류 — 정답 자세로 메아리마다 지도와 견줌, 녹화 전체 대 돌기 구간 (11-29, ~/replay_1129/echo)
for p in z1:1127_2058_sonar_spin360 z2:1127_2107_spin360_z2_wide z3:1127_2112_spin360_z3 z4:1127_2118_spin360_z4 d2049:1127_2049_sonar_spin_design; do
  $B ~/limo_bags/${p#*:} --params $Y --echo-csv ${p%%:*}_echo.csv > ${p%%:*}_echo.txt; done
# 집계: 맞음 |r − r_exp| ≤ 0.25 · 짧음 · 긺 · 안 보임(r_exp = inf), 센서별 — echo_split.txt
split() { awk -F, -v a=$2 -v b=$3 -v z=$1 -v p=$4 'NR>1&&(p=="all"||($1>=a&&$1<=b)){s=($2~/left/)?"L":"R"; n[s]++; if($4=="inf")u[s]++; else {d=$3-$4; if(d<=0.25&&d>=-0.25)o[s]++; else if(d<0)sh[s]++; else lg[s]++}}
  END{printf "%-5s %-4s 맞음 %2.0f/%2.0f  짧음 %2.0f/%2.0f  긺 %2.0f/%2.0f  안보임 %2.0f/%2.0f  (n %d/%d)\n",z,p,100*o["L"]/n["L"],100*o["R"]/n["R"],100*sh["L"]/n["L"],100*sh["R"]/n["R"],100*lg["L"]/n["L"],100*lg["R"]/n["R"],100*u["L"]/n["L"],100*u["R"]/n["R"],n["L"],n["R"]}' $1_echo.csv; }
for w in "z1 6.70 30.53" "z2 3.50 26.89" "z3 6.55 30.22" "z4 6.67 30.51" "d2049 7.76 34.50"; do set -- $w; split $1 $2 $3 all; split $1 $2 $3 spin; done
