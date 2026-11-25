"""몸통(출력 자세 = 지붕 좌표 그대로)의 서포트가 필요한 면을 덩어리별로 — 어디(발사대 좌표 L)·넓이·기운 각. 사용: python tools/overhang_where.py [deg=45]"""
import os, sys, math, collections, json
import numpy as np, trimesh
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "cad"))
import build_v3 as B
def clusters(m, deg=45.0, tol=0.3, eps=1e-4):
    n = m.face_normals; c = m.triangles_center; a = m.area_faces; z0 = m.bounds[0][2]
    sel = (n[:, 2] < -math.cos(math.radians(deg)) - eps) & (c[:, 2] > z0 + tol)
    idx = np.where(sel)[0]; s = set(idx.tolist()); g = collections.defaultdict(list)
    for i, j in m.face_adjacency:
        if i in s and j in s: g[i].append(j); g[j].append(i)
    seen = set(); out = []
    for i in idx:
        if i in seen: continue
        st = [i]; comp = []; seen.add(i)
        while st:
            k = st.pop(); comp.append(k)
            for q in g[k]:
                if q not in seen: seen.add(q); st.append(q)
        out.append(comp)
    out.sort(key=lambda c_: -a[c_].sum()); return out, float(a[sel].sum())
if __name__ == "__main__":
    deg = float(sys.argv[1]) if len(sys.argv) > 1 else 45.0
    m = B.to_t(B.build_body())                      # 지붕 좌표(밑면 z 0 = 출력 자세)
    cl, tot = clusters(m, deg); n = m.face_normals; c = m.triangles_center; a = m.area_faces
    th = math.radians(B.TH); cs, sn = math.cos(th), math.sin(th)
    def toL(p): dx, dz = p[:, 0] - B.XAX, p[:, 2] - B.HAX; return np.c_[B.AXL[0] + dx * cs + dz * sn, p[:, 1], B.AXL[1] - dx * sn + dz * cs]
    print(f"서포트 면(아래로 {deg:.0f}° 넘게) 합 {tot:.1f} mm², 덩어리 {len(cl)}")
    rows = []
    for comp in cl:
        ar = float(a[comp].sum())
        if ar < 3: continue
        cc = c[comp]; L = toL(cc); nn = (n[comp] * a[comp][:, None]).sum(0); nn /= np.linalg.norm(nn)
        # 다리(브리지)로 건널 수 있는 폭: 면의 짧은 변
        ext = cc.max(0) - cc.min(0)
        rows.append(dict(area=round(ar, 1), roof_x=[round(float(cc[:, 0].min()), 1), round(float(cc[:, 0].max()), 1)], y=[round(float(cc[:, 1].min()), 1), round(float(cc[:, 1].max()), 1)],
                         roof_z=[round(float(cc[:, 2].min()), 1), round(float(cc[:, 2].max()), 1)], L_x=[round(float(L[:, 0].min()), 1), round(float(L[:, 0].max()), 1)],
                         L_z=[round(float(L[:, 2].min()), 1), round(float(L[:, 2].max()), 1)], from_down_deg=round(math.degrees(math.acos(-nn[2])), 0)))
        print(rows[-1])
    json.dump(dict(total_mm2=tot, clusters=rows), open(os.path.join(B.D, "overhang_body.json"), "w"), ensure_ascii=False, indent=1)
