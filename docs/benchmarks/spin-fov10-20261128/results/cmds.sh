# 젯슨 ~/spin_eval_ws (main 2ffcf6ae + spin_localize.fov 시험 옵션) 에서 돌림. 출력은 ~/replay_1128/{v2,fov10g,sweep}
# 지도 전체 15° (v2/*_spin-global_1.txt, smoke_mode_scale1.yaml = imu_scale 1.0)
# run.sh: Y=smoke_mode_scale1.yaml; smoke_replay ~/limo_bags/<녹화> --params $Y --spin-global > ~/replay_1128/v2/<이름>_spin-global_1.txt
bash ~/replay_1128/v2/run.sh 1127_2058_sonar_spin360 spin-global z1 1
bash ~/replay_1128/v2/run.sh 1127_2107_spin360_z2_wide spin-global z2 1
bash ~/replay_1128/v2/run.sh 1127_2112_spin360_z3 spin-global z3 1
bash ~/replay_1128/v2/run.sh 1127_2118_spin360_z4 spin-global z4 1
bash ~/replay_1128/v2/run.sh 1127_2123_spin360_z5 spin-global z5 1
bash ~/replay_1128/v2/run.sh 1127_2049_sonar_spin_design spin-global d2049 1
# 지도 전체 10°
cd ~/spin_eval_ws && ./build/limo_fire_navigation/smoke_replay ~/limo_bags/1127_2058_sonar_spin360 --params src/limo_fire/limo_fire_navigation/config/smoke_mode.yaml --set spin_localize.fov=0.17453 --spin-global > ~/replay_1128/fov10g/z1.txt 2>&1
cd ~/spin_eval_ws && ./build/limo_fire_navigation/smoke_replay ~/limo_bags/1127_2107_spin360_z2_wide --params src/limo_fire/limo_fire_navigation/config/smoke_mode.yaml --set spin_localize.fov=0.17453 --spin-global > ~/replay_1128/fov10g/z2.txt 2>&1
cd ~/spin_eval_ws && ./build/limo_fire_navigation/smoke_replay ~/limo_bags/1127_2112_spin360_z3 --params src/limo_fire/limo_fire_navigation/config/smoke_mode.yaml --set spin_localize.fov=0.17453 --spin-global > ~/replay_1128/fov10g/z3.txt 2>&1
cd ~/spin_eval_ws && ./build/limo_fire_navigation/smoke_replay ~/limo_bags/1127_2118_spin360_z4 --params src/limo_fire/limo_fire_navigation/config/smoke_mode.yaml --set spin_localize.fov=0.17453 --spin-global > ~/replay_1128/fov10g/z4.txt 2>&1
cd ~/spin_eval_ws && ./build/limo_fire_navigation/smoke_replay ~/limo_bags/1127_2123_spin360_z5 --params src/limo_fire/limo_fire_navigation/config/smoke_mode.yaml --set spin_localize.fov=0.17453 --spin-global > ~/replay_1128/fov10g/z5.txt 2>&1
cd ~/spin_eval_ws && ./build/limo_fire_navigation/smoke_replay ~/limo_bags/1127_2049_sonar_spin_design --params src/limo_fire/limo_fire_navigation/config/smoke_mode.yaml --set spin_localize.fov=0.17453 --spin-global > ~/replay_1128/fov10g/d2049.txt 2>&1
cd ~/spin_eval_ws && ./build/limo_fire_navigation/smoke_replay ~/limo_bags/1124_explore_spin3 --params src/limo_fire/limo_fire_navigation/config/smoke_mode.yaml --set spin_localize.fov=0.17453 --spin-global > ~/replay_1128/fov10g/s1124.txt 2>&1
# 둘레 15° · 10°
cd ~/spin_eval_ws && ./build/limo_fire_navigation/smoke_replay ~/limo_bags/1124_explore_spin3 --params src/limo_fire/limo_fire_navigation/config/smoke_mode.yaml  --spin --spin-window 44.5,50 > ~/replay_1128/sweep/base__f1124.txt 2>&1
cd ~/spin_eval_ws && ./build/limo_fire_navigation/smoke_replay ~/limo_bags/1127_2049_sonar_spin_design --params src/limo_fire/limo_fire_navigation/config/smoke_mode.yaml  --spin  > ~/replay_1128/sweep/base__f2049.txt 2>&1
cd ~/spin_eval_ws && ./build/limo_fire_navigation/smoke_replay ~/limo_bags/1127_2058_sonar_spin360 --params src/limo_fire/limo_fire_navigation/config/smoke_mode.yaml  --spin  > ~/replay_1128/sweep/base__z1.txt 2>&1
cd ~/spin_eval_ws && ./build/limo_fire_navigation/smoke_replay ~/limo_bags/1127_2107_spin360_z2_wide --params src/limo_fire/limo_fire_navigation/config/smoke_mode.yaml  --spin  > ~/replay_1128/sweep/base__z2.txt 2>&1
cd ~/spin_eval_ws && ./build/limo_fire_navigation/smoke_replay ~/limo_bags/1127_2112_spin360_z3 --params src/limo_fire/limo_fire_navigation/config/smoke_mode.yaml  --spin  > ~/replay_1128/sweep/base__z3.txt 2>&1
cd ~/spin_eval_ws && ./build/limo_fire_navigation/smoke_replay ~/limo_bags/1127_2118_spin360_z4 --params src/limo_fire/limo_fire_navigation/config/smoke_mode.yaml  --spin  > ~/replay_1128/sweep/base__z4.txt 2>&1
cd ~/spin_eval_ws && ./build/limo_fire_navigation/smoke_replay ~/limo_bags/1124_explore_spin3 --params src/limo_fire/limo_fire_navigation/config/smoke_mode.yaml --set spin_localize.fov=0.17453 --spin --spin-window 44.5,50 > ~/replay_1128/sweep/fov10__f1124.txt 2>&1
cd ~/spin_eval_ws && ./build/limo_fire_navigation/smoke_replay ~/limo_bags/1127_2049_sonar_spin_design --params src/limo_fire/limo_fire_navigation/config/smoke_mode.yaml --set spin_localize.fov=0.17453 --spin  > ~/replay_1128/sweep/fov10__f2049.txt 2>&1
cd ~/spin_eval_ws && ./build/limo_fire_navigation/smoke_replay ~/limo_bags/1127_2058_sonar_spin360 --params src/limo_fire/limo_fire_navigation/config/smoke_mode.yaml --set spin_localize.fov=0.17453 --spin  > ~/replay_1128/sweep/fov10__z1.txt 2>&1
cd ~/spin_eval_ws && ./build/limo_fire_navigation/smoke_replay ~/limo_bags/1127_2107_spin360_z2_wide --params src/limo_fire/limo_fire_navigation/config/smoke_mode.yaml --set spin_localize.fov=0.17453 --spin  > ~/replay_1128/sweep/fov10__z2.txt 2>&1
cd ~/spin_eval_ws && ./build/limo_fire_navigation/smoke_replay ~/limo_bags/1127_2112_spin360_z3 --params src/limo_fire/limo_fire_navigation/config/smoke_mode.yaml --set spin_localize.fov=0.17453 --spin  > ~/replay_1128/sweep/fov10__z3.txt 2>&1
cd ~/spin_eval_ws && ./build/limo_fire_navigation/smoke_replay ~/limo_bags/1127_2118_spin360_z4 --params src/limo_fire/limo_fire_navigation/config/smoke_mode.yaml --set spin_localize.fov=0.17453 --spin  > ~/replay_1128/sweep/fov10__z4.txt 2>&1
