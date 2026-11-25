"""README.md 를 결과 파일(JSON)에서 만든다 — 숫자를 손으로 옮기지 않으려고. 사용: python tools/make_readme.py
읽는 것: sim/results.json·results.md, sim/stress_v3.json, sim/loads_v3.json, sim/bumper_fem2d.json, sim/ref_v21_*.json, cad/check_v3.json, cad/layer_support.json, cad/overhang_faces.json, cad/build_info.json, cad/v3_params.json"""
import os, json, math
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
J = lambda *p: json.load(open(os.path.join(ROOT, *p), encoding="utf-8"))
R = J("sim", "results.json"); S = J("sim", "stress_v3.json"); L = S["loads"]; BF = J("sim", "bumper_fem2d.json"); C = J("cad", "check_v3.json")
LS = J("cad", "layer_support.json"); OV = J("cad", "overhang_faces.json"); BI = J("cad", "build_info.json"); P = J("cad", "v3_params.json")
V21 = J("sim", "ref_v21_stress.json"); FP = {k: J("sim", f"ref_v21_fem_{k}.json") for k in ("plunger_orig", "plunger_v21", "lever_orig", "lever_v21", "sear_orig")}
cur, v21, v3 = R["원본"], R["V2.1"], R["V3"]; c5, w5, v5 = R["원본 공 5"], R["V2.1 공 5"], R["V3 공 5"]; ca, wa, va = R["원본 모든 요인"], R["V2.1 모든 요인"], R["V3 모든 요인"]
rows = S["rows"]
def row(part, where):
    return next(r for r in rows if r["part"] == part and r["where"].startswith(where))
def life(sig, uts): return 2e6 if sig <= 0.1 * uts else 2e6 * (0.1 * uts / sig) ** 5.5
def shots(n): return "200 만 이상" if n >= 2e6 else (f"{n / 1e4:.1f} 만".replace(".0 만", " 만") if n >= 1e4 else f"{int(round(n, -2)):,}" if n >= 1000 else f"{int(round(n, -1))}")
sb, sp_, sl = row("썰매", "멈춤(완충"), row("썰매", "발사 가속 — 고무줄"), row("썰매", "걸린 채 버팀 — 걸쇠")
lv, sh, st_, leaf, bm = row("레버", "갈래(장전"), row("걸쇠", "갈고리"), row("걸쇠", "꼬리"), row("걸쇠", "판 용수철 — 발사"), row("완충", "굽이 다리")
pin = row("걸쇠 축 핀 Ø5", "양쪽 안쪽"); hs = row("썰매", "완충 없이")
dn, dd = BF["dynamic"]["normal"], BF["dynamic"]["design"]
ring_life = 1 / (1 - math.exp(-math.pi * 0.03 * 5.5))   # 쏜 뒤 울림(손실 계수 0.03 가정)까지 치면 수명이 나뉘는 몫 ≈ 2.5
sled_il = max(r["stress_MPa"] for r in rows if r["part"] == "썰매" and "층 사이" in r["mode"])
# 원본·V2.1 을 같은 피로 곡선으로(평소 하중 = 설계의 v_mean / v_imp 또는 1 / 1.5)
r_imp_cur = cur["speed_mean"] / V21["load"]["V_IMP_cur"]; r_imp_v21 = v21["speed_mean"] / V21["load"]["V_IMP_v21"]
pl_cur = FP["plunger_orig"]["interlayer_tension"]["p995_away"]; pl_v21 = FP["plunger_v21"]["interlayer_tension"]["p995_away"]
lev_cur = FP["lever_orig"]["inlayer_tension"]["p995_away"]; lev_v21 = FP["lever_v21"]["inlayer_tension"]["p995_away"]
g = BI["grams"]
def t_results(names, keys):
    return None
res_md = open(os.path.join(ROOT, "sim", "results.md"), encoding="utf-8").read().strip()
# 강도 표
def st_table():
    out = ["| 부품 | 자리 | 받는 방식 | 응력(설계 하중) / 허용 MPa | 안전율 | 평소 응력 MPa | 피로 수명(발) | 근거 | 비고 |", "|---|---|---|---|---|---|---|---|---|"]
    for r in rows:
        lf = shots(r["life_shots"]) if "life_shots" in r else "—"
        out.append(f'| {r["part"]} | {r["where"]} | {r["mode"]} | {r["stress_MPa"]} / {r["allow_MPa"]:.1f} | **{r["SF"]}** | {r.get("normal_MPa", "—")} | {lf} | {r["src"]} | {r["note"]} |')
    return "\n".join(out)
def holes_table():
    out = ["| # | V3 x, y (mm) | V3 지름 | 원본 받침대 x, y | 원본 지름(가장 긴 / 넓이로 본) |", "|---|---|---|---|---|"]
    for i, (a, b) in enumerate(zip(C["roof_holes"]["v3"], C["roof_holes"]["original_cradle"]), 1):
        out.append(f"| {i} | {a[0]:+.1f}, {a[1]:+.1f} | {a[2]:.1f} | {b[0]:+.2f}, {b[1]:+.2f} | {b[2]:.1f} / {b[3]:.2f} |")
    return "\n".join(out)
def fits_table():
    out = ["| 맞물림 | 틈(한쪽, mm) | 저장소 기준 |", "|---|---|---|"]
    ref = {"썰매 옆": "미끄럼 0.4 보다 좁게 0.25 — 조준(좌우 틀어짐)을 위해. 닿는 곳은 앞뒤 9 mm 받침 4 곳뿐", "썰매 판": "핀 ↔ 홈 0.2~0.3", "썰매 ↔ 몸통": "—", "걸쇠 축 핀 Ø5 ↔ 걸쇠": "핀 ↔ 구멍 0.2~0.3", "걸쇠 축 핀 ↔ 몸통": "축 ↔ 축 구멍 0.2",
           "걸쇠 ↔ 안쪽": "핀 ↔ 홈 0.2~0.3", "완충 꽂이": "핀 ↔ 홈 0.2~0.3", "완충 딸깍": "걸림 깊이", "걸쇠 축 핀 딸깍": "걸림 깊이", "걸쇠 축 핀 축": "—", "썰매 ↔ 뒤": "—", "서보 몸통": "사다 쓰는 부품 0.4, 처지는 천장 +1",
           "서보 플랜지": "—", "공 통 소켓": "원본과 같은 지름(소켓 안 Ø45.2 ↔ 통 바깥 Ø44.8 = 0.2, 다각형 메시라 0.13 으로 잡힘)", "공(40.0)": "공 ↔ 통로 0.8", "공 ↔ 공 통": "공 ↔ 통로 0.8", "레버 ↔": "—"}
    for k, v in C["fits"].items():
        rr = next((x for kk, x in ref.items() if k.startswith(kk)), "—")
        out.append(f"| {k} | {v if not isinstance(v, list) else ' / '.join(str(x) for x in v)} | {rr} |")
    return "\n".join(out)
def sup_table():
    nm = {"print_body_v3.stl": "몸통(V3)", "print_sled_v3.stl": "썰매", "print_lever_v3.stl": "레버", "print_sear_v3.stl": "걸쇠", "print_sear_pin_v3.stl": "걸쇠 축 핀", "print_bumper_v3.stl": "완충",
          "print_body.stl": "원본 몸통", "print_cradle.stl": "원본 받침", "print_plunger.stl": "원본 플런저", "print_lever_M3.stl": "원본 레버", "print_sear.stl": "원본 걸쇠"}
    out = ["| 부품(출력 자세) | 허공에서 시작하는 곳(섬) 개수·넓이 mm² | 다리(브리지) 넓이·가장 긴 것 | 그 밖 튀어나온 곳 mm² | 아래로 45° 넘는 면 넓이 mm² |", "|---|---|---|---|---|"]
    for k, n in nm.items():
        v = LS[k]; out.append(f'| {n} | {v["island_n"]} · {v["island_area"]} | {v["bridge_area"]} · {v["bridge_longest"]} mm | {v["overhang_area"]} | {OV[k]["area_mm2"]} |')
    return "\n".join(out)
pct = lambda a, b: f"{100 * a / b:.2f} %"
A = v3["at_1p2m"]; Ac = cur["at_1p2m"]; Aw = v21["at_1p2m"]; A5 = v5["at_1p2m"]; Ac5 = c5["at_1p2m"]
bump_life_n = bm["life_shots"]
txt = f"""# 탁구공 발사대 V3 (LIMO 화재 로봇) — PLA 만으로, 쏠 때마다 같은 곳에

> **조준(같은 조건 시뮬 300 발씩)** — 초속 흩어짐 **{pct(cur["speed_sd"], cur["speed_mean"])} → {pct(v3["speed_sd"], v3["speed_mean"])}**(원본 → V3, V2.1 은 {pct(v21["speed_sd"], v21["speed_mean"])}), 1.2 m 탄착 높이 σ **{100 * Ac["h_sd"]:.2f} → {100 * A["h_sd"]:.2f} cm**(V2.1 {100 * Aw["h_sd"]:.2f}), 평균 왼쪽 휨 **{100 * Ac["y_mean"]:+.2f} → {100 * A["y_mean"]:+.2f} cm**. 좌우 σ 는 **{100 * Ac["y_sd"]:.2f} → {100 * A["y_sd"]:.2f} cm 로 그대로**이고, 공 통에 5 개를 채우면 **{100 * A5["y_sd"]:.2f} cm 로 원본({100 * Ac5["y_sd"]:.2f})보다 나쁘다** — 높이·휨은 잡았고 좌우 흩어짐은 못 줄였다. 넘어뜨림 창(높이 ±0.45 cm·좌우 3 cm)에 드는 비율 {100 * cur["band_both"]:.0f} % → **{100 * v3["band_both"]:.0f} %**.
>
> **망치(썰매)** — 가장 약한 곳(멈출 때 가로대)이 설계 하중(고무줄 1.5 배 + 2σ 속도)에서 **{sb["stress_MPa"]} MPa = 안전율 {sb["SF"]}**(층 안. 층 사이는 안전율 {row("썰매", "멈춤 — 층 사이 전단")["SF"]} 이상), 평소 응력으로 센 피로 수명 **{shots(sb["life_shots"])} 발**. 원본 플런저는 같은 잣대로 안전율 0.72(층 사이 인장 {pl_cur} MPa)·약 {shots(life(pl_cur * r_imp_cur, 37.0))} 발, V2.1 은 0.78·약 {shots(life(pl_v21 * r_imp_v21, 37.0))} 발이었다. 매 발 PLA 끼리 부딪혀 1.8 kN 을 받던 것을 **PLA 굽이 용수철 완충이 {L["sled_bumper"]["F_static_side_N"]:.0f} N(썰매가 받는 첫 충격은 {L["sled_bumper"]["F_total_N"] / 2:.0f} N)으로 받는다**. 썰매는 판 밑면을 바닥에 두고 뽑아 힘이 층 안으로만 흐른다.
>
> **약한 곳(솔직히)** — **완충이 소모품이다**: 설계 하중 안전율 **{bm["SF"]}**, 평소 {bm["normal_MPa"]} MPa → 설계 곡선으로 약 **{shots(bump_life_n)} 발**(쏜 뒤 울림까지 치면 — 손실 계수 0.03 가정 — 약 {shots(bump_life_n / ring_life)} 발). 걸쇠의 판 용수철도 안전율 **{leaf["SF"]}**·약 {shots(leaf["life_shots"])} 발(손계산). 둘 다 다시 뽑으면 되는 10 g·6 g 짜리지만, **완충이 부러진 그 발에는 썰매 날개가 홈 앞끝에 직접 부딪혀 {hs["stress_MPa"]} MPa(강도 51)까지 가 금 갈 수 있다** — 완충을 100 발마다 보고, 없으면 쏘지 말 것. 레버 {lv["SF"]}, 걸쇠 갈고리 {sh["SF"]}·꼬리 {st_["SF"]}, 걸쇠 축 핀 {pin["SF"]}.
>
> **출력** — 몸통은 서포트가 완전히 없지는 않다: 15° 기운 채 밑받침을 바닥에 두고 뽑으므로 LIMO 뒤 턱 위로 뜬 **뒤 꼬리 4 곳에 판에서 올라오는 서포트**가 필요하고, 옆 홈 뒤끝의 **떼어내는 이음 2 개를 니퍼로 잘라야** 썰매가 들어간다. 나머지 다섯 부품은 서포트 없음. 출력·슬라이스는 하지 않았다 — 모든 숫자는 시뮬·계산이다.

작성 2026-11-25. 원본: `juyoung020/limo_fire_ws` `sim/mujoco_ball_mvp/assets/actual_launcher/`(지금 실물, 읽기만). 앞선 판: `../limo_launcher_v2/`(V2.1, 7e3882e).
모양 = `cad/build_v3.py`(manifold3d, 치수는 `cad/params.py` 한 곳), 조립·그림·`launcher_v3.blend` = `blender/make_blend.py`(Blender 4.5.16 LTS, `blender -b`).

![LIMO 위 V3](render/v3_on_limo.png)

## 0. 한눈에 — 원본 / V2.1 / V3

같은 MuJoCo 조건(같은 씨앗 = 같은 무작위 조건, 한 번 맞춘 뒤 발마다 바뀌는 것만, 받침 강성 3 배 가정, 300 발씩). 원본·V2.1 은 V2.1 때의 시뮬(`sim/sim_mc.py`, 7e3882e 그대로), V3 은 `sim/sim_v3.py`.

| 항목 | 원본(지금 실물) | V2.1 | **V3** |
|---|---|---|---|
| 초속 평균 m/s | {cur["speed_mean"]:.2f} | {v21["speed_mean"]:.2f} | **{v3["speed_mean"]:.2f}** |
| 초속 σ (%) | {pct(cur["speed_sd"], cur["speed_mean"])} | {pct(v21["speed_sd"], v21["speed_mean"])} | **{pct(v3["speed_sd"], v3["speed_mean"])}** |
| 1.2 m 탄착 높이 σ cm (300 발 범위) | {100 * Ac["h_sd"]:.2f} ({100 * Ac["h_range"]:.1f}) | {100 * Aw["h_sd"]:.2f} ({100 * Aw["h_range"]:.1f}) | **{100 * A["h_sd"]:.2f} ({100 * A["h_range"]:.1f})** |
| 1.2 m 좌우 평균(휨) cm, + = 왼쪽 | {100 * Ac["y_mean"]:+.2f} | {100 * Aw["y_mean"]:+.2f} | **{100 * A["y_mean"]:+.2f}** |
| 1.2 m 좌우 σ cm (범위) | {100 * Ac["y_sd"]:.2f} ({100 * Ac["y_range"]:.1f}) | {100 * Aw["y_sd"]:.2f} ({100 * Aw["y_range"]:.1f}) | {100 * A["y_sd"]:.2f} ({100 * A["y_range"]:.1f}) |
| 〃 공 통에 5 개일 때 좌우 σ / 높이 σ cm | {100 * Ac5["y_sd"]:.2f} / {100 * Ac5["h_sd"]:.2f} | {100 * w5["at_1p2m"]["y_sd"]:.2f} / {100 * w5["at_1p2m"]["h_sd"]:.2f} | {100 * A5["y_sd"]:.2f} / {100 * A5["h_sd"]:.2f} |
| 넘어뜨림 높이 띠(15.2~16.1 cm) 안 | {100 * cur["band_h"]:.0f} % | {100 * v21["band_h"]:.0f} % | **{100 * v3["band_h"]:.0f} %** |
| 높이 띠 + 좌우 3 cm (치우침 그대로) | {100 * cur["band_both"]:.0f} % | {100 * v21["band_both"]:.0f} % | **{100 * v3["band_both"]:.0f} %** |
| 고무줄·마찰·받침까지 바뀔 때(모든 요인 200 발) 초속 σ / 높이 σ cm | {pct(ca["speed_sd"], ca["speed_mean"])} / {100 * ca["at_1p2m"]["h_sd"]:.2f} | {pct(wa["speed_sd"], wa["speed_mean"])} / {100 * wa["at_1p2m"]["h_sd"]:.2f} | {pct(va["speed_sd"], va["speed_mean"])} / {100 * va["at_1p2m"]["h_sd"]:.2f} |
| 걸린 동안 망치 좌우 틀어짐 | {cur["hold"]["yaw_hold_mean_deg"]:+.2f}° | {v21["hold"]["yaw_hold_mean_deg"]:+.2f}° | **{v3["hold"]["yaw_hold_mean_deg"]:+.2f}°** |
| 장전 중 망치 좌우 틀어짐(최대) | {cur["hold"]["yaw_cock_max_mean_deg"]:.2f}° | {v21["hold"]["yaw_cock_max_mean_deg"]:.2f}° | {v3["hold"]["yaw_cock_max_mean_deg"]:.2f}° |
| 쏘는 순간 공 자리 σ (앞뒤 · 좌우 · 위아래) mm | 둥근 총신(Ø41.6) 바닥에 얹힘 — 좌우로 ±0.8 놀 수 있음 | 같음 | **{v3["ball_seat"]["sd_mm"][0]:.2f} · {v3["ball_seat"]["sd_mm"][1]:.2f} · {v3["ball_seat"]["sd_mm"][2]:.2f}** (45° 두 면에 앉음) |
| 망치(플런저·썰매) 안전율 — FEM, 가장 약한 곳 | **0.72** (층 사이 인장 {pl_cur} MPa) | **0.78** ({pl_v21} MPa) | **{sb["SF"]}** (층 안 {sb["stress_MPa"]} MPa. 층 사이는 안전율 {row("썰매", "멈춤 — 층 사이 전단")["SF"]}) |
| 망치 피로 수명(평소 하중, 같은 곡선) | 약 {shots(life(pl_cur * r_imp_cur, 37.0))} 발 | 약 {shots(life(pl_v21 * r_imp_v21, 37.0))} 발 | **{shots(sb["life_shots"])} 발** |
| 레버 안전율(FEM) / 수명 | 0.61 ({lev_cur} MPa — 매 발 몸통에 닿아 서보 멈춤 토크) / 약 {shots(life(lev_cur, 51.0))} 발 | 3.93 / 200 만 이상 | **{lv["SF"]}** / {shots(lv["life_shots"])} |
| 걸쇠 안전율(FEM) | 이빨 4.6 | 이빨 5.5 | 갈고리 {sh["SF"]} · 꼬리 {st_["SF"]} · 판 용수철 **{leaf["SF"]}**(손) |
| 걸쇠 축 핀 | 1.97 (외팔) | 14.2 | {pin["SF"]} (양쪽 받침, 빠짐 막는 딸깍 끝) |
| 멈춤 | PLA 끼리, 1.78 kN, 눌림 안전율 1.37 | PLA 끼리, 2.24 kN, 1.55 | PLA 완충 {L["sled_bumper"]["F_static_side_N"]:.0f} N x 2, 완충 안전율 **{bm["SF"]}**·약 {shots(bump_life_n)} 발 |
| 움직이는 질량(망치) | 18.0 g | 24.1 g | {g["sled"]:.1f} g |
| 출력 부품 수(몸통 쪽) / 철물 | 몸통·받침·받침대·축 핀·플런저·핀·레버·걸쇠·걸쇠 핀 | + 롤러·볼트·너트·받침 축 | 몸통(받침·밑받침 일체)·썰매·레버·걸쇠·걸쇠 핀·완충 2 / 서보와 그 나사, 혼 M3 4, 지붕 M3 8, 고무줄 2 |

![1.2 m 탄착](render/impact_1p2m.png)

- 사용자가 말한 실물(1.2 m 에서 1~수십 cm 흩어짐, 평균 3 cm 왼쪽)과 비교하면 시뮬 원본은 휨 {100 * Ac["y_mean"]:+.1f} cm·높이 범위 {100 * Ac["h_range"]:.0f} cm 로 방향은 맞고 크기는 작다 — **시뮬은 흩어짐을 작게 본다**(6 절). 그래서 "V3 이 원본보다 몇 배"라는 비율만 믿고, 절대값은 실물 시험(7 절)으로 다시 잰다.
- V3 의 초속이 고른 까닭: 고무줄이 **썰매가 완충에 닿기 2 mm 앞에서 느슨해지고**, 공은 완충에 닿는 순간 떨어져 나간다 — 놓이는 자리·마찰이 조금 달라도 고무줄이 준 에너지는 같다. 남은 초속 흩어짐의 {100 * v3["speed_contrib"]["share"].get("hyst", 0):.0f} % 는 고무줄 이력(늘였다 놓을 때 잃는 0~5 %)이라 기구로는 더 못 줄인다.
- **좌우 σ 는 못 줄였다.** 나가는 각(좌우) σ {v3["yaw_sd"]:.2f}°(원본 {cur["yaw_sd"]:.2f}°)는 썰매 자세·공 자리와 상관이 없고(상관 0.1 이하) 총신 안에서 공이 얻는 옆 속도에서 온다. 공 통에 5 개면 {v5["yaw_sd"]:.2f}° 로 커진다(원본은 {c5["yaw_sd"]:.2f}° 그대로) — 위에 쌓인 공이 썰매 지느러미를 누르는 것과 관련 있어 보이나 원인을 끝까지 좁히지 못했다. 다음에 할 일 1 순위.

## 1. 구조 — 무엇을 왜 바꿨나

| 사용자가 말한 문제 | 원본에서의 까닭 | V3 |
|---|---|---|
| 망치가 뽑으면 계속 부러진다 | 통 모양 플런저를 세워 뽑아 층이 발사 방향에 수직 → 멈출 때(1.8 kN) 귀·앞판을 층 사이로 뜯는다(안전율 0.72). 레버는 발사 각에서 몸통에 닿아 매 발 서보 멈춤 토크 | **썰매**: 납작한 틀을 눕혀 뽑아 층이 발사 방향과 나란(힘이 층 안). **PLA 굽이 용수철 완충** 2 개가 멈춤을 받는다(다리 두께를 굽힘 모멘트에 맞춰 바꿔 겉면 응력을 고르게). 레버는 발사 각 −24° 에서 아무 데도 안 닿고 −29.5° 에 멈춤 턱 |
| 오차 없이 공이 딱 들어가게 | 둥근 총신(틈 0.8)에 공이 얹혀 좌우로 놀고, 플런저 앞면도 통 안에서 0.4 씩 논다 | 총신 아래를 **45° 두 면(V 길)** 으로 — 공이 두 면에 앉으면 가운데가 총신 축이다(시뮬 좌우 σ 0.00 mm). 위·옆은 0.8 틈 그대로. 위에 쌓인 공은 썰매 지느러미가 받쳐 쏠 공과 {C["stack_isolation"]["gap_shot_ball_to_stack_ball_mm"]:.1f} mm 떨어져 있다 |
| 고무줄 당길 때 걸쇠가 좌우로 틀어진다 | 걸쇠·레버가 왼쪽에만 있어 걸린 힘이 핀 한쪽 끝에 걸림(걸린 동안 1.04° 틀어짐) | **걸쇠를 총신 밑 가운데 하나로**: 가로대 가운데 다리를 걸고, 걸린 힘선이 걸쇠 축을 지난다. 고무줄 2 개는 좌우 대칭(±45.5). 걸쇠는 축 양옆 0.3 mm 받침 사이에서만 돈다 → 걸린 동안 0.00° |
| 걸쇠 축 핀이 빠진다 | 민 핀 | **−y 끝 머리 Ø8 + +y 끝 갈라진 딸깍 끝**: 두 다리가 오므라들며(한쪽 0.45 mm) 구멍 Ø5.4 를 지나 벽 바깥에서 한쪽 0.4 mm 씩 벌어져 걸린다. 빼려면 두 다리를 집게로 오므려야 한다 |
| 평균 3 cm 왼쪽 휨 | 한쪽 걸쇠 | 좌우 대칭 → 시뮬 {100 * A["y_mean"]:+.2f} cm |
| 높이 흩어짐 | 초속이 발마다 3.6 % 흔들림 | 느슨한 고무줄 + 완충에서 놓임 → {pct(v3["speed_sd"], v3["speed_mean"])} |

- **레버는 갈래 하나**(가운데에서 +y 로 10.8 mm)로 뒀다. 두 갈래로 대칭으로 밀면 장전 중 틀어짐({v3["hold"]["yaw_cock_max_mean_deg"]:.2f}°, 안내 틈 0.25 mm 안에서 생기는 값)이 0.09° 로 줄지만(시뮬) ① 두 갈래를 잇는 다리가 가운데 걸쇠 꼬리 위를 지나야 해서 눕혀 뽑으면 반대쪽 갈래가 허공에 뜨고(서포트) ② 그 다리가 비틀리는 양(약 0.2 mm)이 안내 틈과 비슷해 실제로는 반쯤만 나눠 민다. 걸리는 순간 걸쇠 이빨(폭 6)에서의 어긋남은 0.08 mm 이고, 레버가 물러난 뒤(쏘기 전)는 0.00° 라 조준에는 영향이 없다 — V2.1 도 장전 중 1.08° 였다.
- **뒤 고리**: 옆 홈이 뒤끝까지 트여 있어(썰매를 뒤에서 넣는다) 위 몸통은 앞쪽 38 mm 에서만 아래 몸통과 붙는다. 뒤끝에서 둘을 묶는 닫힌 고리를 둬 홈 높이(썰매 위아래 틈 0.3)와 좌우 어긋남을 잡는다. 넘겨받은 중간 결과에는 이 고리가 열려 있었다(위·아래가 안 이어짐) — 닫았다.
- **완충은 소모품으로 설계했다**: 몸통 주머니에 위에서 꽂고 딸깍 턱(걸림 0.4 mm)으로 물린다. 좌우 같은 부품.
- 고무줄 걸이는 두 자리: 보통(쉴 때 2 mm 느슨) / 세게(9 mm 더 당김 → 느슨함 없음, 초속은 빨라지지만 고른 초속의 이점이 줄어든다).

그림: 옆에서 자른 것 `render/v3_cut_rest.png`(쉼) · `v3_cut_cock.png`(장전 끝, 공 떨어짐) · `v3_cut_latch.png`(걸림) · `v3_cut_trip.png`(발사) · `v3_cut_lever_lane.png`, 걸쇠 가까이 `v3_latch_closeup.png`, 핀 `v3_pin_snap_end.png`·`v3_pin_head.png`·`v3_pin_and_sear.png`, 완충 `v3_bumper_side.png`·`v3_bumper_part.png`, 뒤 고리 `v3_rear_ring.png`, 떼어내는 이음 `v3_rear_print_tabs.png`, 썰매 `v3_sled.png`·`v3_sled_under.png`, 움직이는 부품만 `v3_moving_parts.png`, 출력 부품 `v3_print_parts.png`, 단면 `render/sec_*.png`.

![걸린 자리 단면](render/v3_cut_latch.png)

## 2. 조준 흩어짐 — 몬테카를로 전체 표

무작위 조건(V2.1 과 같음): 고무 이력 0~5 %, 마찰 0.32~0.38, ITTF 공 2.67~2.77 g·40.00~40.55 mm, 장전 각 ±2°, 서보 전원(힘 0.85~1.05), 공 떨어지는 자리 ±2 mm. "모든 요인"은 여기에 고무줄 세기 ±5 %·걸이 자리 ±1 mm·마찰 0.25~0.45·받침 강성 ±20 % 를 더한 것(판을 새로 조립했을 때의 편차).
"띠 가운데 맞는 거리"는 평균 탄착 높이가 15.65 cm 가 되는 거리이고 그 아래 비율들은 그 거리에서 잰 것이다.

{res_md}

- 모든 요인을 흔들면 V3 도 초속 σ {pct(va["speed_sd"], va["speed_mean"])} 로 원본({pct(ca["speed_sd"], ca["speed_mean"])})과 비슷해진다 — 고무줄 세기·걸이 자리가 바뀌면 에너지가 그대로 바뀌기 때문이다. 즉 **고무줄을 갈거나 다시 조립하면 사거리 표를 다시 맞춰야 하고**, 맞춘 뒤 발마다의 흩어짐이 위 첫 표다.
- 걸린 자리 σ 0.001 mm·공 자리 σ 0.08 mm 는 시뮬 값(강체·이상적 치수)이라 실물 공차는 들어 있지 않다.

## 3. 강도·피로

하중(V2.1 과 같은 잣대): 고무줄 최대 장력 x 1.5 — 걸린 힘 {L["sled_latch"]["F_x_N"]:.1f} N(양쪽 합), 장전 끝 한쪽 {L["meta"]["F_band_max_15_N"]:.2f} N. 멈춤 = 썰매 속도(평균 + 2σ, 모든 요인 {L["meta"]["v_sled_hi_all"]:.2f} m/s) x √1.5 = {L["meta"]["v_imp"]:.2f} m/s, 썰매 {L["meta"]["m_sled_g"]:.2f} g → 한쪽 완충이 {L["meta"]["U_sled_design_mJ"] / 2:.0f} mJ(평소 {L["meta"]["U_sled_normal_mJ"] / 2:.0f} mJ). 레버 = 장전 최대 토크 x 1.5 가 서보 멈춤 토크(20.3 kg·cm)를 넘어 멈춤 토크로 묶음.
강도(출력 PLA, Prusament 기술 자료): 층 안 51 · 층 사이 37 · 압축 60 MPa. **안전율** = (강도 x 0.4) / 설계 하중 응력 — 층 안 20.4, 층 사이 14.8 MPa.
**피로 수명**(이번에 더함) = 출력 PLA 설계 곡선 N = 2x10⁶ x (0.10 x 강도 / σ)^5.5 (Ezeh·Susmel, 기울기 5.5·2x10⁶ 회 한계 = 강도의 10 %, 살아남을 확률 90 % 이상, 최대 응력 기준)에 **평소 하중 응력**을 넣은 것. 이 곡선에서 "강도 x 0.4"는 약 1000 발, 5000 발을 버티려면 층 안 {S["fatigue"]["allow_at_5000_shots_MPa"]["inlayer"]} · 층 사이 {S["fatigue"]["allow_at_5000_shots_MPa"]["interlayer"]} MPa 아래여야 한다. 보수적인 설계 곡선이라 평균 수명은 이보다 길다.
FEM: 부품은 복셀 8 절점 요소(0.35~0.4 mm, 선형 탄성 E 3000·ν 0.36, 상대 잔차 1e-8, 고정 경계 2 mm 밖 요소의 99.5 백분위 — V2.1 과 같은 잣대) `sim/fem_v3.py`, 완충은 2 차원 평면응력 + 시간 풀이 `sim/bumper_fem2d.py`.

{st_table()}

- **썰매(망치)**: 가장 큰 응력은 멈출 때 완충이 닿는 띠 뒤 가로대 뒷면(층 안 굽힘). 썰매가 받는 힘은 완충 용수철 힘({L["sled_bumper"]["F_static_side_N"]:.0f} N)이 아니라 **받이에 처음 부딪히는 봉우리 {L["sled_bumper"]["F_total_N"] / 2:.0f} N**(설계, 평소 {L["sled_bumper"]["F_normal_side_N"]:.0f} N)으로 잡았다 — 완충의 받이·줄기를 폭 4 mm·0.12 g 으로 줄여 이 봉우리를 낮췄다(봉우리 ∝ √부딪히는 질량). 층 사이 응력은 모두 {sled_il} MPa 아래(안전율 {14.8 / sled_il:.1f} 이상) — 원본이 부러지던 방식(층 사이로 뜯김)은 없어졌다.
- **완충**: 정적으로는 평소 {dn["static_sigma_MPa"]:.1f} MPa 인데, 완충 자체 질량({BF["mass_g"]:.1f} g, 움직이는 몫 {BF["eff_mass_g"]:.1f} g)이 썰매 반쪽(4.6 g)과 비슷해 부딪히는 동안 {dn["dyn_factor"]:.2f} 배로 커진다({dn["dyn_sigma_max_MPa"]:.1f} MPa, {dn["dyn_sigma_t_ms"]:.1f} ms 에). 눌림은 평소 {dn["dyn_x_max_mm"]:.1f} mm, 공 없이 쏴도 {L["meta"]["bumper_x_dry_mm"]:.1f} mm — 다리끼리 닿는 {BF["self_contact"]["x_touch_mm"]:.1f} mm·마지막 멈춤 14 mm 안쪽. 응력이 부피의 제곱근에 반비례해서(같은 에너지) 이 크기(46.9 x 10 x 72 mm)에서는 여기까지다 — 절반으로 낮추려면 부피 4 배가 든다. **PLA 만으로 매 발 {L["meta"]["U_sled_normal_mJ"]:.0f} mJ 를 받는 값**이고, TPU·고무판이면 이 부품이 필요 없다.
- **완충 없이 쏘면**(부러졌거나 안 꽂음) 썰매 날개가 홈 앞끝에 {L["sled_hardstop"]["F_total_N"]:.0f} N 으로 부딪혀 {hs["stress_MPa"]} MPa(정적 강도 51 대비 {hs["SF"]}) — **한 발에 날개 뿌리가 금 갈 수 있다. 완충을 확인하고 쏠 것.**
- **걸쇠 판 용수철**: 손계산(길이 45·두께 1.35·폭 6, 예압 1.5 mm + 발사 때 3.8 mm). 걸쇠 무게가 이빨을 내리는 쪽(1.8 N·mm)이라 예압 5 N·mm 를 더 약하게 못 한다. 부러지면 걸쇠가 안 올라와 걸리지 않으므로 바로 알 수 있다.
- 원본·V2.1 값은 V2.1 보고(`../limo_launcher_v2/README.md` 0 절, `sim/ref_v21_*.json`)의 것이다. 하중은 각 판의 자기 속도로 잡았다.

## 4. 저장소 규칙(CLAUDE.md) 검사

### 4.1 전체 조립 · 움직이는 범위 겹침 (`cad/check_v3.py` → `cad/check_v3.json`)

짝부품: DS3218(원본 build_launcher.py 의 STEP 실측 덩어리), 원본 공 통·마개 메시, 공(40.0~40.55), LIMO 몸체 메시(AgileX), 원본 받침대 메시.

| 검사 | 범위·간격 | 겹침 mm³ | 가장 가까운 틈 mm |
|---|---|---|---|
| 썰매 ↔ 몸통 | 마지막 멈춤 +{C["sled_body"]["hard_stop_x"]:.0f} ~ 장전 끝 +2° ({C["sled_body"]["x_range"][1]:.1f}), 1 mm | **{C["sled_body"]["max_overlap_mm3"]}** | {C["sled_body"]["min_gap_mm"]["x0"]} (쉼·걸림·장전 모두) |
| 썰매를 뒤에서 넣는 길(뒤 고리 안) | {C["sled_insert_from_rear"]["x_range"][0]:.0f} ~ {C["sled_insert_from_rear"]["x_range"][1]:.0f}, 2 mm | **{C["sled_insert_from_rear"]["max_overlap_mm3"]}** (떼어내는 이음을 안 자르면 {C["sled_insert_from_rear"]["with_print_tabs_overlap_mm3"]}) | {C["sled_insert_from_rear"]["min_gap_in_ring_mm"]} |
| 레버 ↔ 몸통 · 서보 | {C["lever_body"]["q_range"][0]:.0f}° ~ +{C["lever_body"]["q_range"][1]:.0f}°, 1° | **{C["lever_body"]["max_overlap_mm3"]}** · {C["lever_body"]["lever_vs_servo_max_mm3"]} | {C["lever_body"]["min_gap_mm"]["q0"]} |
| 걸쇠 ↔ 몸통 | 0 ~ 10°, 1° (쓰는 범위: 장전 중 {C["sled_sear_cam"]["max_th"]}°, 발사 {C["lever_trip_sear_angle"][-2][1]}°) | **{C["sear_body"]["max_overlap_mm3"]}** | {C["sear_body"]["first_touch_deg"]}° 에서 처음 닿음(멈춤) |
| 걸쇠 축 핀 ↔ 몸통 · 걸쇠 · 썰매 · 레버 | 전 범위 | {abs(C["sear_pin"]["pin_vs_body_mm3"])} · {C["sear_pin"]["pin_vs_sear_mm3"]} · {C["sear_pin"]["pin_vs_sled_max_mm3"]} · {C["sear_pin"]["pin_vs_lever_max_mm3"]} | 구멍 {C["sear_pin"]["gap_pin_body"]}, 썰매 {C["sear_pin"]["gap_pin_sled_min"]} |
| 레버 ↔ 걸쇠(장전 쪽) | 0 ~ +{C["lever_sear_up"]["q_range"][1]:.0f}°, 걸쇠 0° / 6° 눌린 채 | {C["lever_sear_up"]["max_overlap_mm3"]} / {C["lever_sear_up"]["max_overlap_sear_cammed_6deg_mm3"]} | — |
| 썰매 ↔ 레버(쉼·발사 각) | 썰매 길 전체 | {C["sled_lever"]["park_max_overlap_mm3"]} · {C["sled_lever"]["trip_max_overlap_mm3"]} | — |
| 완충 ↔ 몸통 · 썰매 | 쉼, 썰매 뒤로 간 자리 | {C["bumper"]["bumper_vs_body_mm3"]} · {C["bumper"]["sled_rest_vs_bumper_mm3"]} | 꽂이 {C["bumper"]["gap_bumper_body"]} |
| 서보 ↔ 몸통, 공 통 ↔ 몸통 · 마개 | 조립 자세 | {abs(C["servo"]["servo_vs_body_mm3"])}, {C["hopper"]["tube_vs_body_mm3"]} · {abs(C["hopper"]["cap_vs_tube_mm3"])} | 공 통 {C["hopper"]["gap"]} |
| 공 길 | 떨어지는 길(2 mm) + 총신(공 40.55) | {C["ball"]["drop_overlap_mm3"]} · {C["ball"]["bore_max_overlap_mm3"]} | 레버(쉼)와 {C["ball"]["gap_ball_lever_park"]} |
| 장전 끝의 공 ↔ 걸쇠 | 앞면에 닿은 자리 | {C["ball_at_cock"]["cock"]["overlap_sear_if_at_face_mm3"]} (장전이 2° 넘치면 공이 앞면 {C["ball_at_cock"]["cock_plus2deg"]["gap_to_face_mm"]} mm 앞 걸쇠 비탈에 먼저 얹힘 — 썰매가 걸림 자리로 나오며 다시 민다) | — |
| LIMO | 표면 점 30 만 개 중 부품 안에 든 수 | 몸통 {C["limo"]["inside_body"]} · 원본 받침대 {C["limo"]["inside_original_cradle"]} (둘 다 지붕 면 띠 z ≤ 5.03 — 메시 지붕이 5 mm 높게 그려진 자리), 움직이는 부품·서보 {C["limo"]["inside_moving_parts"]} | 뒤 턱 위 {C["limo"]["body_min_z_behind_x_m70"] - C["limo"]["limo_max_z_under_rear"]:.1f} |
| LIMO 안테나·화면·뒤 턱까지 거리 | 지붕 면을 뺀 표면 점 | — | 몸통 {C["limo_clearance_mm_above_roof"]["몸통"]} · 서보 {C["limo_clearance_mm_above_roof"]["서보"]} · 레버 {C["limo_clearance_mm_above_roof"]["레버(장전)"]} · 완충 {C["limo_clearance_mm_above_roof"]["완충 L"]} · 썰매·공 통 25 넘음 |

- 0 이 아닌 값은 모두 뜻한 것: 걸린 자리 맞닿음 {C["latch"]["overlap_at_latch_mm3"]} mm³(1 mm 더 나가면 {C["latch"]["overlap_1mm_fwd"]} — 검사가 살아 있다는 확인), 판 용수철 예압 {C["sear_body"]["leaf_on_post_overlap_mm3"]} mm³, 마지막 멈춤을 0.3 mm 넘겼을 때 {C["sled_body"]["hard_stop_overlap_0_3_past"]} mm³.
- 고무줄 길이: 원본과 같은 고리(Ø6 핀 두 개에서 가운데 사이 31.7 mm 일 때 힘 0, 고리 82.25 mm)를 V3 의 기둥(4 x 10)·걸이(용골 달린 Ø6)에 감으면 쉴 때 {C["band_loop"]["stretch_per_side_mm"]["rest"]} mm(느슨), 걸렸을 때 {C["band_loop"]["stretch_per_side_mm"]["latch"]} mm — 시뮬이 쓰는 값(−2.0 / 37.0)과 0.1 mm 안. 넘겨받은 치수는 감기는 몫을 빼지 않아 쉴 때 0.7 mm 당겨져 있었다 — 기둥 자리를 2.6 mm 앞으로 옮겨 고쳤다.

### 4.2 원본이 지키던 조건 — 원본 메시에서 재서 대조

**LIMO 지붕 나사 구멍**(지붕 좌표, 밑판 z 1.5 mm 단면에서 잼):

{holes_table()}

8 곳 모두 자리·지름이 같다(원본의 1·3 번은 각도 서보 주머니에 일부 깎여 작게 잡힌 것 — 설계 지름은 3.4). 밑판은 107 x 88 x 3 mm.

| 조건 | 원본(메시에서 잼) | V3 |
|---|---|---|
| 총구 선 | 받침 15°, 회전축 지붕 (−25, 62), 총구 x 22 | 같은 자세·같은 총구 x 22 (`params.py` AX·X_AX·H_AX·PITCH) → 조준 yaml 의 muzzle_offset 그대로 |
| 공 통 끼움 | 통 소켓 안 Ø45.2 ↔ 몸통 통 바깥 Ø44.8·구멍 Ø41.6 | 같은 지름(원본 공 통·마개를 그대로 쓴다) |
| 서보 자리 | DS3218 STEP 실측(몸통 40.1 x 20.1, 플랜지 54.7, 구멍 49.4 x 10) | 같은 값, 옆 틈 0.4·천장 +0.6 |
| LIMO 뒤 턱 | 원본 받침은 x ≥ −70 | 뒤 턱(최고 {C["limo"]["limo_max_z_under_rear"]:.1f} mm) 위로 {C["limo"]["body_min_z_behind_x_m70"]:.1f} mm 부터 |

### 4.3 서포트 (`tools/layer_support.py` — 출력 자세를 0.2 mm 층으로 잘라 아래 층이 받쳐 주지 않는 곳, `tools/overhang.py` — 면 법선)

저장소 스킬의 overhang_regions.py 는 이 PC(리눅스)에 없어 같은 일을 하는 스크립트를 썼다. 면 법선만 보면 허공에서 시작하는 뾰족한 밑 모서리를 못 잡아 층 단면 검사를 더했다.

{sup_table()}

- **몸통에 서포트가 필요한 곳 = 섬 4 곳**: 뒤 꼬리 아래 상자 벽 밑 2 줄(각 4.1 x 13 mm 에서 시작해 앞으로 33 mm, 지붕 좌표 z 52.5 — LIMO 뒤 턱 때문에 받침 벽을 못 내린 자리)과 뒤 고리 바깥 기둥 발 2 곳(3 x 6.5 mm). 모두 밑받침 밖이라 **"판에서만(build plate only)" 서포트**로 받친다. 뒤 꼬리는 15° 로 뒤로 내려가는 모양이라 45° 규칙으로는 없앨 수 없었다(45° 로 깎으면 걸쇠 축 자리가 없어진다).
- **떼어내는 이음 2 개**(옆 홈 뒤끝, 4.2 x 5.6 x 1 mm): 위 몸통의 가장 낮은 곳이 뒤끝 홈 천장이라 허공에서 시작한다 → 홈 바닥에서 올라온 얇은 판이 받친다. 출력 뒤 니퍼로 자른다(썰매는 가장 뒤로 가도 그 1 mm 앞까지만 온다).
- 다리(브리지): 가운데 길 천장·총신 바닥 밑(양쪽 벽 사이 25.3 mm, 15° 기운 천장), 서보 자리 천장(20.4 mm), 뒤 고리 가로대(24 mm). 총신 천장은 평평한 곳 폭 5.9 mm 의 뾰족 지붕.
- 그 밖 튀어나온 곳 {LS["print_body_v3.stl"]["overhang_area"]} mm² 는 대부분 뒤 꼬리(서포트 자리)와 옆 홈 천장 턱(폭 1 mm 가 층마다 0.5 mm 씩 앞으로 — 한쪽이 45° 면에 붙어 있어 서포트 없이 나온다. 썰매 윗면을 누르는 면이라 출력 뒤 확인할 곳).
- 모양으로 없앤 것: 걸쇠 축 받침·고무줄 걸이 밑 용골(걸이는 출력 자세에서 똑바로 아래를 보게), 완충 덩어리·걸쇠 축 바깥 받침의 밑 끝을 몸통 안에서 시작하게, 혼 자리(Ø22) 45° 지붕, 서보 쪽 벽 드라이버 구멍 눈물방울, 썰매·레버·걸쇠·완충·핀은 눕혀서.
- 원본 대비: 원본 몸통은 눕혀 뽑아 섬이 거의 없다(1.3 mm²) — **받침·밑받침을 한 덩어리로 만든 값이 뒤 꼬리 서포트다.** 플런저는 원본이 면 1169 mm² 를 받쳐야 했고 썰매는 {OV["print_sled_v3.stl"]["area_mm2"]} mm²(모두 14 mm 이하 다리).

### 4.4 끼움 틈

{fits_table()}

## 5. 부품 · 철물 · 출력 · 조립

| 부품 | 파일 | 수 | 무게 g | 출력 자세 | 크기 mm |
|---|---|---|---|---|---|
| 몸통 + 15° 받침 + 밑받침 | `stl/print_body_v3.stl` | 1 | 약 {g["body_at_50pct"]:.0f} (속 찬 것의 0.5 로 어림) | 밑받침이 바닥(파일 그대로). 서포트 = 판에서만 | {BI["body"]["ext"][0]:.0f} x {BI["body"]["ext"][1]:.0f} x {BI["body"]["ext"][2]:.0f} |
| 썰매(망치) | `stl/print_sled_v3.stl` | 1 | {g["sled"]:.2f} | 판 밑면이 바닥, 서포트 없음 | {BI["sled"]["ext"][0]:.0f} x {BI["sled"]["ext"][1]:.0f} x {BI["sled"]["ext"][2]:.1f} |
| 레버 | `stl/print_lever_v3.stl` | 1 | {g["lever"]:.2f} | 혼 쪽 면이 바닥 | {BI["lever"]["ext"][0]:.0f} x {BI["lever"]["ext"][2]:.0f} x {BI["lever"]["ext"][1]:.1f} |
| 걸쇠(판 용수철 일체) | `stl/print_sear_v3.stl` | 1 | {g["sear"]:.2f} | 옆면이 바닥 | {BI["sear"]["ext"][0]:.0f} x {BI["sear"]["ext"][2]:.0f} x {BI["sear"]["ext"][1]:.0f} |
| 걸쇠 축 핀 Ø5 | `stl/print_sear_pin_v3.stl` | 1 (+ 여분) | {g["sear_pin"]:.2f} | 눕혀서(깎은 평면이 바닥, 층이 길이 방향) | Ø5 x {BI["sear_pin"]["ext"][1]:.0f} |
| 완충 | `stl/print_bumper_v3.stl` | 2 (+ 여분 2) | {g["bumper"]:.2f} | 옆면이 바닥 | {BI["bumper"]["ext"][0]:.0f} x {BI["bumper"]["ext"][2]:.0f} x {BI["bumper"]["ext"][1]:.0f} |
| 공 통 · 마개 | 원본 `print_hopper_tube.stl` · `print_hopper_cap.stl` | 1 · 1 | 22.7 · 6.4 | 원본대로 | — |

출력 설정(제안, 시험 안 함): X2D 0.4 노즐·0.20 mm·Bambu PLA Basic. 썰매·레버·걸쇠·핀·완충은 **벽 4 줄 + 채움 100 %**(가늘어서 사실상 다 벽 — FEM 이 속 찬 것으로 풀었다). 몸통은 벽 3 줄·채움 15 %, 서포트 "판에서만"·문턱 45°.

**철물(꼭 필요한 것만)**

| 철물 | 수 | 왜 |
|---|---|---|
| 서보 DS3218 (6 V) + 동봉 금속 혼 + 혼 가운데 나사 | 1 | 장전·발사(조건: 서보 1 개 유지) |
| 서보 동봉 고정 나사(셀프 태핑) | 4 | 서보 플랜지를 몸통에(Ø2.0 밑구멍, 나사산은 PLA 에 직접) |
| M3 나사(혼의 나사 구멍에) | 4 | 레버를 혼에 — 원본 `print_lever_M3` 와 같은 자리(가운데 Ø7, 홈 4 개 r 6~10) |
| M3 나사(LIMO 지붕) | 8 | 지붕에 고정 — 원본 받침대와 같은 구멍 8 곳 |
| 고무줄(유니아트 4 cm) | 2 | 발사(조건: 고무줄 유지) |

볼트·너트·핀·용수철·고무판은 없다(V2.1 의 M8 출력 볼트·너트·롤러·받침 축도 없앰). 새로 사야 하는 철물 없음.

**조립 순서**
1. 몸통의 떼어내는 이음 2 개(옆 홈 뒤끝)를 니퍼로 자르고 자국을 줄로 민다. 뒤 꼬리 서포트를 뗀다.
2. 서보를 +y 쪽 자리에 옆에서 넣고 나사 4 개. 혼을 끼운다.
3. 레버를 가운데 길 뒤에서 넣어 혼에 M3 4 개(−y 벽의 큰 구멍으로 드라이버). 쉼 자리 = 갈래가 앞으로 {P["LEVER_PARK_DEG"]:.0f}° 기운 자리.
4. 걸쇠를 뒤에서 넣고(판 용수철 끝을 몸통 기둥 위에 얹음), **걸쇠 축 핀을 −y 쪽에서 밀어 넣어 +y 벽 바깥에서 "딸깍" 벌어지는 것을 확인**.
5. 썰매를 뒤 고리 안으로 넣어(날이 옆 홈에) 걸쇠를 손으로 눌러 지나가게 한 뒤 앞까지 민다.
6. 완충 2 개를 주머니에 위에서 꽂는다(딸깍). 받이가 썰매 날개 앞면에 닿는지 본다.
7. 고무줄 2 개를 썰매 기둥과 몸통 걸이(보통 자리 = 뒤쪽 걸이)에 건다. 공 통·마개.
8. LIMO 지붕에 M3.

펌웨어: 레버 각이 원본과 다르다 — 쉼 0 기준 **장전 +{P["LEVER_COCK_DEG"]}°(원본 +66°), 발사 {P["LEVER_TRIP_DEG"]:.0f}°(원본 −25°)**. 장전 끝에서 1.0 s 버팀, 150°/s 로 쉼 자리 복귀는 그대로. `aim/launcher_v3.yaml` 의 servo 절.

## 6. 시뮬·계산의 한계

- **출력하지 않았다.** 끼움 틈·서포트·다리 처짐·딸깍 끝이 실제로 되는지는 뽑아 봐야 안다. 특히 썰매 안내 틈 0.25(저장소 기준 0.4 보다 좁음)와 옆 홈 천장 턱.
- 시뮬은 흩어짐을 작게 본다: 강체, 이상적 치수, 고무줄은 선형 용수철 + 이력 0~5 %(온도·늘어짐·개체 차 없음), 받침은 용수철 2 개(강성 3 배는 가정 — 실측 없음), 공–면 마찰 한 값. 실물 원본이 1~수십 cm 인데 시뮬 원본은 높이 범위 {100 * Ac["h_range"]:.0f} cm.
- 공 통에 5 개일 때 좌우 σ 가 커지는 원인을 좁히지 못했다(MuJoCo 접촉 수치 잡음일 가능성 포함).
- V3 시뮬의 완충은 한 덩어리 질량 + 용수철이다(완충 자체의 울림은 `bumper_fem2d.py` 가 따로 봄). 장전 끝 공–걸쇠 접촉, 고무줄이 걸이에서 미끄러지는 것은 없다.
- 피로: 설계 곡선은 인장 시편(R 0.1 안팎) 자료이고 여기는 굽힘·충격이다. 0.4 배 허용은 V2.1 때부터 잠정. PLA 는 오래 눌려 있으면 풀린다 — 걸쇠 판 용수철 예압(4.5 MPa)이 몇 주 뒤 얼마나 남는지 모른다.
- 썰매가 받는 첫 충격 봉우리는 "덩어리 질량 + 날개 용수철" 어림이다(±50 % 로 볼 것). 완충 FEM 은 2 차원(받이가 폭 가운데 4 mm 라 생기는 폭 방향 차이 없음)·감쇠 없음·작은 변형.
- 원본·V2.1 은 V2.1 때의 시뮬 그대로다. V3 시뮬의 공 통 구멍 벽은 CAD 와 같은 모양(안장)으로 고쳤는데 — 넘겨받은 모델은 네모로 뚫려 있어 장전 때 공이 끼는 가짜 현상(서보 토크 0.9~1.0)이 있었다 — 원본 쪽 모델은 손대지 않았다.
- 서보: 공식 데이터시트·STEP 없음(판매처 값). 장전 끝에서 서보가 고무줄을 버티며 2° 쯤 덜 간다(시뮬) — 공 떨어질 여유 5 mm 로 덮었다.

## 7. 실물 시험 절차 (뽑은 뒤)

1. **끼움**: 썰매를 손으로 밀어 걸림 없이 끝에서 끝까지 가는지, 기울여서 제 무게로 미끄러지는지(안 되면 날 옆면을 0.05 씩 줄로). 걸쇠가 판 용수철로 제자리에 돌아오는지. 핀 딸깍.
2. **고무줄 없이 서보만**: 쉼 → 장전(+{P["LEVER_COCK_DEG"]}°) → 쉼 → 발사({P["LEVER_TRIP_DEG"]:.0f}°)를 20 번. 장전 끝에서 공이 떨어지는지, 걸쇠에 걸린 자리가 매번 같은지(자로 ±0.5 mm), 발사 각에서 레버가 어디에도 안 닿는지.
3. **공 없이 5 발 금지** — 완충이 가장 세게 눌린다(10.7 mm). 한 발만 쏴서 완충이 다리끼리 안 닿는지 폰 슬로모션(240 fps)으로 본다.
4. **초속**: 폰 240 fps 로 총구 앞 30 cm 를 옆에서 찍어 20 발. 평균이 {v3["speed_mean"]:.2f} m/s 의 ±10 %, σ 가 1.5 % 아래면 시뮬과 맞는 것. 3 % 를 넘으면 고무줄이 쉴 때 느슨한지(2 mm)부터 본다.
5. **탄착**: 1.2 m 에 모눈 판을 세우고 공에 먹지·분필을 묻혀 **공 통에 1 개씩 넣어 10 발, 5 개 채워 10 발**, 그리고 0.9 m·1.5 m 에서 10 발씩. 잴 것: 높이 σ(시뮬 {100 * A["h_sd"]:.1f} cm), 좌우 평균(시뮬 {100 * A["y_mean"]:+.1f} cm — 0 에서 1 cm 넘게 벗어나면 고무줄 두 개의 세기 차), 좌우 σ(시뮬 {100 * A["y_sd"]:.1f} cm, 5 개일 때 {100 * A5["y_sd"]:.1f} cm — 이 차이가 실물에도 있는지).
6. **조준 값 고치기**: 4·5 의 결과로 `aim/launcher_v3.yaml` 의 speed_mps·exit_pitch_deg·exit_yaw_bias_deg·시그마들을 바꾼다.
7. **내구**: 100 발마다 완충 다리 안쪽 모서리(이음 옆)와 걸쇠 판 용수철 뿌리, 썰매 가로대 뒷면(완충 닿는 곳 뒤)에 흰 줄(금)이 생기는지. 500 발까지 가면 완충 수명 어림을 고친다.
8. 받침 강성: 총구를 손저울로 1 N 옆·위로 밀어 처짐을 재면 시뮬의 가정(3 배)을 맞출 수 있다.

## 8. 파일 · 다시 만들기

| 경로 | 내용 |
|---|---|
| `cad/params.py` → `cad/v3_params.json` | 치수 원본(CAD·시뮬이 같이 읽음) |
| `cad/build_v3.py` | 부품 모양 → `stl/`, `sim/v3_mass.json`, `cad/build_info.json` |
| `cad/check_v3.py` → `cad/check_v3.json` | 전체 조립·움직임 겹침·틈·나사 구멍 대조 |
| `cad/export_asm.py` | 조립 자세 메시(`cad/asm/`, 저장소에는 안 넣음) |
| `blender/make_blend.py` · `tools/shrink_png.py` | `launcher_v3.blend` + `render/v3_*.png` (`blender -b --python blender/make_blend.py`, 그림은 256 색으로 줄임) |
| `tools/layer_support.py` · `overhang.py` · `overhang_where.py` | 서포트 검사 → `cad/layer_support.json` · `overhang_faces.json` · `overhang_body.json` |
| `tools/sections.py` · `draw_sections.py` | 단면 그림 `render/sec_*.png` |
| `sim/sim_v3.py` · `sim_mc.py` · `run_final.sh` | 몬테카를로(`sim/mc/*.jsonl`) |
| `sim/final_tables.py` → `results.json` · `results.md` · `impact_points.json`, `tools/plot_impacts.py` | 비교 표·탄착 그림 |
| `sim/stress_v3.py` · `fem_v3.py`(+ `fem_core.py`) · `bumper_fem2d.py` · `run_strength.sh` | 하중 → FEM → `stress_v3.json` |
| `sim/ref_v21_*.json` · `stress_v21.py` | V2.1 때의 원본·V2.1 값(대조용) |
| `tools/make_aim.py` → `aim/launcher_v3.yaml` | 조준용 값 |
| `tools/make_readme.py` | 이 문서(결과 파일에서 숫자를 읽어 만듦) |
| `sim/mc/pilot/` | 앞선 작업자의 탐색(예전 치수, 재현 안 됨 — 총구를 60 mm 로 늘리면 흩어짐이 커진다는 것만 참고) |

순서: `python cad/params.py && python cad/build_v3.py && python cad/check_v3.py && python cad/export_asm.py` → `sim/run_final.sh all`(12 코어 약 35 분) → `sim/run_strength.sh` → `python sim/final_tables.py && python tools/make_aim.py && python tools/make_readme.py`. 파이썬은 manifold3d·trimesh·shapely·mujoco·pyamg 가 든 환경, 원본 메시는 환경 변수 `LIMO_FIRE_WS`(기본 `~/limo_fire_ws`).

## 9. 조사 · 출처

- 출력 PLA 피로 설계 곡선: Ezeh·Susmel, "On the fatigue strength of 3D-printed polylactide (PLA)" (Procedia Structural Integrity 2018) · "Fatigue strength of additively manufactured polylactide (PLA): effect of raster angle and non-zero mean stresses" (Int. J. Fatigue 2019) — https://eprints.whiterose.ac.uk/133457/ , https://eprints.whiterose.ac.uk/146276/ . 기울기 5.5, 2x10⁶ 회 한계 = 강도의 10 %, 판에 눕혀 뽑으면 결 방향 영향은 작다. (요약을 검색으로 확인했고 원문 자료 점까지는 대조하지 못했다.)
- 출력 PLA 강도(층 안 51·층 사이 37 MPa): Prusament PLA 기술 자료 — V2.1 과 같은 값.
- 탄도(항력 0.45 + 마그누스)·ITTF 공 공차·서보 모델: V2.1 의 `sim_mc.py` 그대로(출처는 `../limo_launcher_v2/README.md`).
- PLA 굽이 용수철 완충을 그대로 쓴 공개 사례는 찾지 못했다 — 응력을 고르게 하는 두께(굽힘 모멘트의 제곱근)는 판 용수철의 등강도 보 원리다.
"""
open(os.path.join(ROOT, "README.md"), "w", encoding="utf-8").write(txt)
print("README", len(txt), "자")
