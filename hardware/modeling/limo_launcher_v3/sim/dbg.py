import sys, json, numpy as np, sim_v3 as V, sim_mc as S
kv = V.parse_kv(sys.argv[1:])
rng = np.random.default_rng(0); r = S.draw(rng, "v3")
r.update(kL=1, kR=1, preL=0, preR=0, ball_m=0.0027, ball_d=40.0, mu=0.35, cock_off=0, tau_s=1, w_s=1, mount=kv.pop("mount",1.0), drop_x=0, drop_y=0, hyst=0)
for k in list(kv):
    if k in r: r[k]=kv.pop(k)
nb=int(kv.pop("n_balls",1)); step=int(kv.pop("step",100))
res = V.run_one(r, n_balls=nb, record=True, **kv); rec=np.array(res.pop("rec"))
print({k:(round(res[k],3) if isinstance(res[k],float) else res[k]) for k in ['ok','speed','held','pin_hold_mm','cock_peak_frac','trip_finger_N','trip_ms','sear_open_deg','bump_max_mm','hard_peak_N','plunger_yaw_cock_max_deg','ball2_gap_mm','sled_vmax'] if k in res})
print("release", res.get("release")); 
if res.get("ok"):
    v=np.array(res["vel"]); print("elev", np.degrees(np.arctan2(v[2],np.hypot(v[0],v[1]))), "yaw", np.degrees(np.arctan2(v[1],v[0])), "omega", np.round(res["omega"],2))
if step:
    print("t lever sled sear b0x b0z b1x b1z bump yaw pitch pz torque")
    for i in range(0,len(rec),step): print(" ".join("%7.2f"%v for v in rec[i]))
