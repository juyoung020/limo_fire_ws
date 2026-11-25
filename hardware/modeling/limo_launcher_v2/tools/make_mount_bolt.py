"""받침 조임 볼트 M8(출력, lib/fasteners.py 둥근 나사산) + 너트: 축 구멍(Ø8.4)으로 −y 볼 → 축받이 → +y 볼을 지나 너트로 조인다.
볼은 축받이와 한쪽 0.2 틈이라, 조이면 볼이 0.2 씩 휘어 축받이를 꽉 문다 → 핀 틈 때문에 생기던 요 흔들림(±0.3°)을 없앰.
출력: 볼트는 세워서(머리가 판), 너트는 눕혀서(라이브러리 규칙)."""
import os, sys
import trimesh
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "lib"))
import fasteners as F

D, PITCH, E = 8.0, 1.5, 0.5
L = 4.0 + 0.2 + 32.0 + 0.2 + 4.0 + 7.0          # 볼 4 + 틈 + 축받이 32 + 틈 + 볼 4 + 너트 7
b = F.bolt(d=D, length=L, pitch=PITCH, e=E)
n = F.nut(d=D, pitch=PITCH, e=E)
out = os.path.join(HERE, "..", "stl")
for name, m in (("print_mount_bolt8.stl", b), ("print_mount_nut8.stl", n)):
    me = m.to_mesh(); tm = trimesh.Trimesh(me.vert_properties[:, :3], me.tri_verts)
    tm.apply_translation([0, 0, -tm.bounds[0][2]])
    tm.export(os.path.join(out, name)); print(name, tm.is_watertight, round(tm.volume / 1000, 2), [round(x, 1) for x in tm.extents])
