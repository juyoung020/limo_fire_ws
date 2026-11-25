"""render/v3_*.png 를 256 색 팔레트로 줄인다(저장소 크기). 시스템 파이썬 + Pillow. 사용: python3 tools/shrink_png.py"""
import glob, os
from PIL import Image
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
for f in sorted(glob.glob(os.path.join(ROOT, "render", "v3_*.png"))):
    im = Image.open(f)
    if im.mode != "P": im.convert("RGB").quantize(colors=256, method=0, dither=0).save(f, optimize=True)
