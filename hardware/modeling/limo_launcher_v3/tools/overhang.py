"""출력 자세 STL 의 서포트가 필요한 면(아래를 45° 넘게 보고, 판 위 0.3 mm 보다 높은 면) 넓이 — 원본과 V2 를 같은 잣대로.
CLAUDE.md 의 overhang_regions.py(Windows 스킬)는 이 PC 에 없어 같은 계산(면 법선·높이)을 직접 한다. 넓이는 mm², 높이(z)별로 묶어 큰 곳 5 개.
사용: python overhang.py <stl> [<stl> ...]"""
import sys, json, collections
import numpy as np, trimesh

def overhang(path, deg=45.0, tol=0.3):
    m = trimesh.load(path)
    n = m.face_normals; c = m.triangles_center; z0 = m.bounds[0][2]
    sel = (n[:, 2] < -np.cos(np.radians(90 - deg))) & (c[:, 2] > z0 + tol)
    by = collections.defaultdict(float)
    for z, a in zip(np.round(c[sel, 2]), m.area_faces[sel]):
        by[float(z)] += float(a)
    top = sorted(by.items(), key=lambda t: -t[1])[:5]
    return dict(area_mm2=round(float(m.area_faces[sel].sum()), 1), top_z=[(z, round(a, 1)) for z, a in top], height_mm=round(float(m.extents[2]), 1))

if __name__ == "__main__":
    out = {p.split("/")[-1]: overhang(p) for p in sys.argv[1:]}
    print(json.dumps(out, ensure_ascii=False, indent=1))
