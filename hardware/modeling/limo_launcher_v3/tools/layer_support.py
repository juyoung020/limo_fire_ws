"""출력 자세 STL 을 층(0.2 mm)으로 잘라 '아래 층이 받쳐 주지 않는 곳'을 찾는다 — 면 법선만 보는 overhang.py 가 못 잡는 것(허공에서 시작하는 섬, 뾰족한 밑 모서리)까지.
층 k 의 단면에서 층 k-1 단면을 (층 높이 x 1.1 + 0.05) 만큼 부풀린 것을 뺀 나머지 = 45° 넘게 튀어나온 곳. 덩어리별로 넓이·자리·'섬'(아래 층과 전혀 안 닿음) 여부,
그리고 다리(브리지)인지: 나머지 조각을 3 mm 부풀렸을 때 아래 층과 두 군데 이상(서로 떨어진 곳)에서 닿으면 양쪽이 받쳐진 다리로 본다.
사용: python tools/layer_support.py <stl> [...]  → JSON(표준 출력)"""
import sys, json, math
import numpy as np, trimesh, manifold3d as m3
from shapely.geometry import Polygon, MultiPolygon
from shapely.ops import unary_union
H = 0.2
def to_shapely(cs):
    polys = [np.asarray(p) for p in cs.to_polygons()]
    if not polys: return Polygon()
    ps = [Polygon(p) for p in polys if len(p) >= 3]
    ext = [p for p, q in zip(ps, polys) if _area(q) > 0]; holes = [p for p, q in zip(ps, polys) if _area(q) < 0]
    u = unary_union(ext) if ext else Polygon()
    return u.difference(unary_union(holes)).buffer(0) if holes else u.buffer(0)
def _area(q): x, y = q[:, 0], q[:, 1]; return 0.5 * float(np.sum(x * np.roll(y, -1) - np.roll(x, -1) * y))
def analyse(path):
    tm = trimesh.load(path); mf = m3.Manifold(m3.Mesh(vert_properties=np.asarray(tm.vertices, np.float32), tri_verts=np.asarray(tm.faces, np.uint32)))
    z0, z1 = tm.bounds[0][2], tm.bounds[1][2]; prev = None; found = []
    for k in range(int((z1 - z0) / H)):
        z = z0 + (k + 0.5) * H; cur = to_shapely(mf.slice(z))
        if prev is not None and not cur.is_empty:
            pb = prev.buffer(0.3)
            for comp in (cur.geoms if hasattr(cur, "geoms") else [cur]):                      # 섬: 아래 층과 전혀 안 닿는 새 조각(넓이 무관 — 점·모서리에서 시작하는 것도)
                if not comp.intersects(pb):
                    found.append(dict(z=round(z - z0, 2), area=round(comp.area, 2), island=True, bridge=False, short=0.0, long=0.0, at=[round(comp.centroid.x, 1), round(comp.centroid.y, 1)]))
            un = cur.difference(prev.buffer(H * 1.1 + 0.05, 8)).buffer(-0.02).buffer(0.02)
            if not un.is_empty:
                for g in (un.geoms if hasattr(un, "geoms") else [un]):
                    if g.area < 0.15: continue
                    comp = next((c for c in (cur.geoms if hasattr(cur, "geoms") else [cur]) if c.intersects(g)), None)
                    if comp is not None and not comp.intersects(pb): continue
                    island = False
                    mrr = g.minimum_rotated_rectangle; xs, ys = mrr.exterior.xy
                    e = sorted([math.hypot(xs[1] - xs[0], ys[1] - ys[0]), math.hypot(xs[2] - xs[1], ys[2] - ys[1])])
                    # 다리(브리지)인가: 긴 쪽 두 끝 바로 바깥(0.5 mm)이 모두 아래 층 위인가
                    P4 = [np.array([xs[i], ys[i]]) for i in range(4)]
                    if math.hypot(*(P4[1] - P4[0])) >= math.hypot(*(P4[2] - P4[1])): ends = ((P4[0] + P4[3]) / 2, (P4[1] + P4[2]) / 2)
                    else: ends = ((P4[0] + P4[1]) / 2, (P4[2] + P4[3]) / 2)
                    ax = ends[1] - ends[0]; L_ = max(np.linalg.norm(ax), 1e-9); ax = ax / L_
                    from shapely.geometry import Point as _P
                    nb = 2 if (pb.contains(_P(*(ends[0] - ax * 0.5))) and pb.contains(_P(*(ends[1] + ax * 0.5)))) else 0
                    found.append(dict(z=round(z - z0, 2), area=round(g.area, 2), island=bool(island), bridge=bool(nb >= 2 and not island), short=round(e[0], 1), long=round(e[1], 1),
                                      at=[round(g.centroid.x, 1), round(g.centroid.y, 1)]))
        prev = cur
    return found
def summarise(found):
    isl = [f for f in found if f["island"]]; br = [f for f in found if f["bridge"]]; ov = [f for f in found if not f["island"] and not f["bridge"]]
    return dict(island_n=len(isl), island_area=round(sum(f["area"] for f in isl), 1), bridge_area=round(sum(f["area"] for f in br), 1), bridge_longest=max([f["long"] for f in br] or [0]),
                overhang_area=round(sum(f["area"] for f in ov), 1), islands=isl[:12], overhangs=sorted(ov, key=lambda f: -f["area"])[:10], bridges=sorted(br, key=lambda f: -f["area"])[:8])
if __name__ == "__main__":
    out = {p.split("/")[-1]: summarise(analyse(p)) for p in sys.argv[1:]}
    print(json.dumps(out, ensure_ascii=False, indent=1))
