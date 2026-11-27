# 초음파 호 → 벽 선 · 성긴 거리 센서 지도 (2026-11-27 받음)

연기 모드 제자리 한 바퀴 초음파로 첫 위치를 잡을 때, 넓은 원뿔(15°) 때문에 메아리가 둥근 호로 번지는 문제를 푸는 선행 연구.
PDF 는 공개본만 받았고(`../fetch.sh sonar_lines`), 공개본이 없으면 링크만. 우리에게 어떻게 썼는지는 `docs/smoke_mode_plan.md`.

| 파일 | 논문 | 주소 | 요점 · 우리에게 |
|---|---|---|---|
| (링크만) | Leonard, *Sonar interpretation using regions of constant depth (RCDs)*, IEE Colloquium on Robot Sensors, 1991 · Leonard & Durrant-Whyte, *Directed Sonar Sensing for Mobile Robot Navigation*, Kluwer 1992 | [IEE 기록](https://search.isc.ac/inventory/49/277891.htm), [Leonard 박사논문 사본](https://www.scribd.com/doc/43273983/sonar-phd) | 회전하는 초음파가 같은 거리를 연달아 재는 구간 = RCD(호). 반사점은 그 구간 **가운데 방향**. 평면·모서리·끝을 반지름이 다른 원기둥으로 통일해 다룸. 우리 `--sonar-rcd`(가운데 점) |
| (링크만) | Moravec & Elfes, *High Resolution Maps from Wide Angle Sonar*, ICRA 1985 | [CMU](https://frc.ri.cmu.edu/~hpm/project.archive/robot.papers/1985/al2.html) | 넓은 빔 초음파 점유 격자의 시작. 호 칸에 "있음" 을 나누고 원뿔 안은 "비었음". 우리 `sonar_map.hpp`, `--sonar-norm`(호 나누기, 우리 녹화에선 개선 없음) |
| (링크만) | 로체스터대 초음파 지도 과제, 2003 | [cs.rochester.edu](https://www.cs.rochester.edu/u/brown/242/assts/termprojs/mapping.pdf) (자동 받기 막힘) | 벽 = 여러 초음파 호에 **함께 접하는 선** → Hough 로 찾음. 우리 `sonar_lines.hpp` 의 바탕 |
| (링크만) | Wang 외, 회전 초음파 스캐너의 선 특징 (Hough · 두 호의 공통 접선), ICRA 2007 | [Springer](https://link.springer.com/doi/10.1007/978-3-540-72847-4_42) | 회전 초음파로 촘촘히 재고 Hough 로 선을 뽑음 — 우리 제자리 한 바퀴와 가장 비슷한 설정 |
| (링크만) | Ribas 외, *Line Extraction from Mechanically Scanned Imaging Sonar*, 2007 | [Girona](https://dugi-doc.udg.edu/bitstream/10256/15966/1/AM-LineExtraction.pdf) | 초음파 모형으로 각 점이 어느 선에 표를 줄지 정하는 고친 Hough (수중 영상 초음파) |
| (링크만) | Yap & Shelton, *SLAM in Large Indoor Environments with Low-Cost, Noisy, and Sparse Sonars*, ICRA 2009 | [UCR](https://www.cs.ucr.edu/~cshelton/papers/YapShe09.html) | 싸고 성긴 초음파로 선분 지도 + 직교 가정 + 입자 필터 |
| (링크만) | Long 외, *Feature Extraction and Mapping Construction for Mobile Robot via Ultrasonic MDP and Fuzzy Model*, Sensors 2018 | [MDPI](https://www.mdpi.com/1424-8220/18/11/3673) (자동 받기 막힘) | 회전하는 저가 초음파 4 개 배열로 물체 자리를 뽑아 지도 |
| `../smoke/2022_zhou_graph-slam-sparse-sensing.pdf` | Zhou, Hu, Liu & Khan, *Efficient 2D Graph SLAM for Sparse Sensing*, IROS 2022 | [arXiv 2312.02353](https://arxiv.org/abs/2312.02353), 코드 `refs/code/sparse_gslam` | 거리 4 개짜리 스캔을 오도메트리로 여러 장 묶어(multiscan) 쪼개고 합치기 + 가중 최소 제곱으로 선분. 레이저 ToF 처럼 **빔이 좁은** 센서 전제 — 초음파 호는 그대로 못 넣음. 선 맞추기 식을 `sonar_lines.hpp` 에 씀 |
| `2024_somaslam_sparse-range-graph-slam.pdf` | Han, Hu, Yang, Kim & Kim, *SoMaSLAM: 2D Graph SLAM for Sparse Range Sensing with Soft Manhattan World Constraints*, arXiv 2024 · RA-L 2025 | [arXiv 2409.15736](https://arxiv.org/abs/2409.15736), 코드 `refs/code/somaslam` | 성긴 거리 SLAM 에 "직교에 가까운 벽" 을 부드러운 제약으로. 위 Zhou 의 후속(같은 선 추출기) |
| `2024_ultrasonic-generative-odometry-mapping.pdf` | Jia 외, *End-to-end Generative Spatial-Temporal Ultrasonic Odometry and Mapping Framework*, arXiv 2412.17343, 2024 | [arXiv 2412.17343](https://arxiv.org/abs/2412.17343) | **연기·먼지 속 SLAM 을 초음파로.** 원뿔이 겹치는 초음파 배열 + 움직임으로 공간 정보를 담고, 학습 모형으로 촘촘한 점구름·자세를 만듦. 우리 2 개 센서·학습 없음과는 다르지만 동기가 같음 |
| (링크만) | McGill 강의 *Arc carving*, 2011 | [cim.mcgill.ca](https://cim.mcgill.ca/~yiannis/417/2011/LectureSlides/ArcCarving.pdf) (404) | 여러 자리의 호를 겹치고 "비었음" 으로 깎아 벽만 남기는 방법 |

## 우리 녹화에 적용해 본 것 (2026-11-27, `1127_1958_sonar_spin_slow` 정확히 360°)
- Hough 공통 접선(`smoke_replay --sonar-lines`): 표가 많은 선 7 개는 라이다 벽에서 평균 0.9 ~ 5.6 cm 안. 다만 선 길이가 0.13 ~ 0.16 m 로 짧고,
  같은 벽이 법선 방향만 다른 여러 선으로 갈림 — **제자리 회전은 센서 자리가 거의 안 바뀌어**(반지름 0.17 m) 평면과 모서리를 가를 시차가 작다.
  벽 하나를 길게 펴려면 다른 자리에서 한 번 더 돌거나(호를 겹침) 움직이면서 모아야 한다(위 Zhou · Wang 도 움직이며 모음).
