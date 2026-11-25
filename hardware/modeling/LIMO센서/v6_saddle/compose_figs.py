"""render/raw/*.png 에 글씨를 넣어 render/*.png 로 붙인다(PIL). 사용: python compose_figs.py"""
import os
from PIL import Image, ImageDraw, ImageFont
D = os.path.dirname(os.path.abspath(__file__)); RAW = os.path.join(D, "render", "raw"); OUT = os.path.join(D, "render")
FONT = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"; FB = "/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc"
f = lambda s, b=False: ImageFont.truetype(FB if b else FONT, s, index=1)       # index 1 = KR


def tile(name, w, cap, sub=None, crop=None):
    im = Image.open(os.path.join(RAW, name + ".png")).convert("RGB")
    if crop: im = im.crop(crop)
    im = im.resize((w, int(im.height * w / im.width)), Image.LANCZOS)
    h = 46 + (30 if sub else 0)
    t = Image.new("RGB", (w, im.height + h), "white"); t.paste(im, (0, 0)); d = ImageDraw.Draw(t)
    d.text((10, im.height + 6), cap, font=f(24, True), fill=(20, 20, 20))
    if sub: d.text((10, im.height + 40), sub, font=f(19), fill=(70, 70, 70))
    return t


def grid(tiles, cols, out, title=None, pad=10):
    w = max(t.width for t in tiles); rows = [tiles[i:i + cols] for i in range(0, len(tiles), cols)]
    hs = [max(t.height for t in r) for r in rows]; th = 56 if title else 0
    g = Image.new("RGB", (cols * w + (cols + 1) * pad, sum(hs) + (len(rows) + 1) * pad + th), "white"); d = ImageDraw.Draw(g)
    if title: d.text((pad, 8), title, font=f(30, True), fill=(0, 0, 0))
    y = pad + th
    for r, h in zip(rows, hs):
        for k, t in enumerate(r): g.paste(t, (pad + k * (w + pad), y))
        y += h + pad
    g.save(os.path.join(OUT, out)); print("saved", out, g.size)


grid([tile("on_limo_front", 900, "앞·왼쪽에서", "빨강 = 고정대, 파랑 = 레이더, 초록 = 열화상"), tile("on_limo_rear", 900, "뒤·왼쪽에서", "흰 상자·은색 = 받침대·카메라(사진 비례 추정 모형)"),
      tile("on_limo_side", 900, "왼쪽 옆에서", "LIMO = 공식 메시(옛 카메라 뺌). 카메라 높이는 WeGo 값(확인 필요)"), tile("fov_persp", 900, "시야 뿔", "노랑 = 깊이 카메라, 주황 = 열화상, 하늘 = 레이더")],
     2, "asm_on_limo.png", "LIMO 위 조립 — 센서 고정대 v6(안장)")
grid([tile("fov_top", 760, "위에서", "노랑(카메라 66.4°)·주황(열화상 55°)·하늘(레이더 ±60°)"), tile("fov_front", 760, "앞에서(카메라가 보는 반대 방향)", "카메라 앞면보다 앞으로 나온 것은 레이더 통 아래쪽뿐(옆 바깥)"),
      tile("fov_side", 760, "오른쪽 옆에서", "열화상 렌즈 끝 = 카메라 앞면. 레이더는 15° 위로"), tile("fov_persp", 760, "비스듬히", "깊이 카메라·열화상 시야 안 겹침 0 mm³ (check_saddle.py)")],
     2, "fov_check.png", "시야 확인 — 깊이 카메라(RGB·깊이)를 가리지 않음")
# 나사 자리
t1 = tile("screw_closeup", 900, "왼쪽 나사 줄 — 바깥에서 육각 렌치(주황)로 앞 나사를 조임", "렌치 길에 걸리는 것 없음(귀 벽은 나사보다 11.5 mm 위)")
t2 = Image.open(os.path.join(RAW, "screw_side.png")).convert("RGB"); d = ImageDraw.Draw(t2); W, H = t2.size
k = W / 62.0; px = lambda x, z: (W / 2 - (x - 2) * k, H / 2 - (z - 6) * k)          # +y 에서 본 정사영: 앞(+x)이 왼쪽
def lab(x, z, txt, dx, dy):
    a = px(x, z); b = (a[0] + dx, a[1] + dy); d.line([a, b], fill=(0, 0, 0), width=3); d.ellipse([a[0] - 5, a[1] - 5, a[0] + 5, a[1] + 5], fill=(0, 0, 0))
    bb = d.textbbox((0, 0), txt, font=f(26, True)); tw = bb[2] - bb[0]
    d.rectangle([b[0] - tw / 2 - 8, b[1] - 4, b[0] + tw / 2 + 8, b[1] + 38], fill=(255, 255, 255), outline=(0, 0, 0)); d.text((b[0] - tw / 2, b[1]), txt, font=f(26, True), fill=(0, 0, 0))
lab(7, 0, "앞 나사: 뺐다가 다시 조임", -170, 190); lab(0, 0, "가운데 너트: 그대로", 60, 250); lab(-7, 0, "뒤 나사 머리: 그대로", 240, 160)
lab(-7, 2.9, "창 윗면이 머리 위에 닿음", 300, -230); lab(9.5, 14, "고정대 볼(두께 2.4)", -200, -200)
t2 = t2.resize((900, int(H * 900 / W)), Image.LANCZOS); t = Image.new("RGB", (900, t2.height + 76), "white"); t.paste(t2, (0, 0))
ImageDraw.Draw(t).text((10, t2.height + 6), "왼쪽 옆에서(앞이 왼쪽) — 볼의 구멍과 아치 창", font=f(24, True), fill=(20, 20, 20))
ImageDraw.Draw(t).text((10, t2.height + 40), "아치 창으로 너트·뒤 머리 위에 내려앉고, 앞 나사가 구멍을 지나 조인다", font=f(19), fill=(70, 70, 70))
grid([t1, t], 2, "screw_closeup.png", "나사 자리 — 받침대 나사 3 개 중 앞 나사 1 개씩만 씀")
# 조립 순서
grid([tile("step1", 760, "① 앞 나사 2 개를 뺀다 (1 분)", "양쪽 나사 줄에서 카메라 쪽(앞) 나사. 2.5 mm 육각 렌치"),
      tile("step2", 760, "② 고정대를 위에서 내려 씌운다 (10 초)", "볼의 아치 창이 너트·뒤 머리 위로. 좌우 귀는 카메라 끝 바깥"),
      tile("step3", 760, "③ 뺀 나사 2 개를 구멍에 넣고 조인다 (1 분)", "손목 힘으로 가볍게(약 0.15~0.25 N·m). 하루 뒤 한 번 더"),
      tile("step4", 760, "④ 레이더: 전선 꽂은 채 위에서 밀어 내린다 (20 초)", "핀 쪽이 위, 안테나(금색 네모)가 앞. 끝에서 걸쇠가 딸깍"),
      tile("step4_rear", 760, "⑤ 열화상: 전선 꽂은 채 뒤에서 밀어 넣는다 (20 초)", "렌즈 통을 구멍에. 옆 걸쇠 2 개가 보드 뒷면을 잡으면 끝"),
      tile("step5", 760, "⑥ 끝 — 전선은 띠 뒤 열쇠 구멍 홈에 끼운다", "모두 약 3~4 분, 공구는 육각 렌치 하나")],
     3, "assembly_steps.png", "조립 순서 (6 단계, 3~4 분)")
grid([tile("print_pose", 760, "출력 자세: 윗면(띠)을 판에", "서포트 없음. 다리 놓기 = 레이더 통 바닥(15.5 mm)"), tile("part_front", 760, "앞·왼쪽"), tile("part_rear", 760, "뒤·오른쪽"),
      tile("part_under", 760, "아래에서"), tile("thermal_ear", 760, "열화상 귀(뒤에서)", "렌즈 구멍·옆 걸쇠 2·윗변 멈춤. 핀 줄은 허공"), tile("radar_ear", 760, "레이더 귀(위에서)", "보드 홈·위 걸쇠. 듀폰은 위로 나옴")],
     3, "print_and_parts.png", "고정대 단품 — print/print_sensor_saddle.stl")

# 실물 사진에 잴 곳 표시
ph = Image.open(os.path.join(D, "ref", "camera_bracket_1125.jpg")).convert("RGB").crop((380, 520, 1180, 1620)); ox, oy = 380, 520
s = 1.5; ph = ph.resize((int(ph.width * s), int(ph.height * s)), Image.LANCZOS); d = ImageDraw.Draw(ph)
P = lambda x, y: ((x - ox) * s, (y - oy) * s)
def dim(a, b, txt, col, off=(12, -14)):
    a, b = P(*a), P(*b); d.line([a, b], fill=col, width=5)
    for q in (a, b): d.ellipse([q[0] - 8, q[1] - 8, q[0] + 8, q[1] + 8], fill=col)
    m = ((a[0] + b[0]) / 2 + off[0], (a[1] + b[1]) / 2 + off[1]); bb = d.textbbox(m, txt, font=f(30, True))
    d.rectangle([bb[0] - 6, bb[1] - 4, bb[2] + 6, bb[3] + 6], fill=(255, 255, 255)); d.text(m, txt, font=f(30, True), fill=col)
dim((560, 672), (560, 1503), "A 바깥면 사이 너비", (220, 0, 0), (14, -40))
dim((612, 640), (668, 640), "B", (0, 90, 220), (-10, -62)); dim((548, 640), (612, 640), "B", (0, 90, 220), (-10, -62))
dim((612, 745), (800, 745), "H 가운데 나사→카메라 뒷면", (0, 130, 0), (-150, 70))
dim((1060, 608), (1060, 1525), "G 카메라 길이", (150, 0, 150), (-250, 60))
dim((672, 728), (672, 762), "F 앞 나사 끝이 나온 길이", (220, 110, 0), (40, -34))
for (x, y), txt in (((668, 655), "앞 나사(빼는 나사)"), ((750, 1532), "앞 나사(빼는 나사)")):
    q = P(x, y); d.ellipse([q[0] - 44, q[1] - 44, q[0] + 44, q[1] + 44], outline=(255, 230, 0), width=6)
    d.text((q[0] + 54, q[1] - 70 if y < 1000 else q[1] - 80), txt, font=f(30, True), fill=(255, 230, 0), stroke_width=3, stroke_fill=(0, 0, 0))
d.rectangle([0, ph.height - 96, ph.width, ph.height], fill=(255, 255, 255))
d.text((12, ph.height - 92), "위에서 본 사진(오른쪽이 로봇 앞). 옆에서 봐야 하는 값: C 세 나사 높이가 같은지,", font=f(26), fill=(0, 0, 0))
d.text((12, ph.height - 50), "E 나사 중심→판 윗변, I 나사 중심→카메라 윗면. D 나사 굵기(M3?), J·M 보드 두께", font=f(26), fill=(0, 0, 0))
ph.save(os.path.join(OUT, "measure_photo.jpg"), quality=88); print("saved measure_photo.jpg", ph.size)
