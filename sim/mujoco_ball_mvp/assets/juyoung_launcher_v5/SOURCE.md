# 발사대 STL 출처

주영의 `juyoung020/limo_fire_ws` 저장소 `main` 커밋 `d0f372a721b9a9aee552f03e0844058a1f226660`에 올라온 `hardware/modeling/탁구공발사대/v5/stl/` 출력용 메시를 MuJoCo 장면용으로 복사했다.

v5는 고무줄·플런저, 레버 서보, 걸쇠, 각도 조절 받침대를 쓰는 자체 설계다. 이 폴더의 파일은 시각 형상이며, `launch.py`는 발사 순간에 기존 검증 속도를 초기 속도로 부여한다. 고무줄 힘, 서보 토크, 플런저 충돌은 동역학으로 풀지 않는다.

원본 설계 및 모델링: <https://github.com/juyoung020/limo_fire_ws/tree/main/hardware/modeling/탁구공발사대/v5>
