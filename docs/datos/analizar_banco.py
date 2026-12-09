"""Resume una captura del banco: python -I analizar_banco.py estatico.jsonl"""
import json, sys, statistics as st, math, collections
T = []; L = []
for ln in open(sys.argv[1], encoding='utf-8'):
    l = json.loads(ln)['l']
    try:
        if l.startswith('$T '): T.append(json.loads(l[3:]))
        elif l.startswith('$L '): L.append(json.loads(l[3:]))
    except Exception: pass
print('registros $T', len(T), '$L', len(L))
def s(k): v = [t[k] for t in T]; return dict(media=round(st.mean(v), 3), sd=round(st.pstdev(v), 3), min=min(v), max=max(v))
for k in ('dps', 'ax', 'ay', 'az', 'tof_mm', 'bias'): print(k, s(k))
print('|a| medio (g)', round(st.mean(math.sqrt(t['ax']**2 + t['ay']**2 + t['az']**2) for t in T), 3))
dt = (T[-1]['t'] - T[0]['t']) / 1000
print('LiDAR rev/s', round((T[-1]['lid_rev'] - T[0]['lid_rev']) / dt, 2), 'puntos/s', round((T[-1]['lid_pts'] - T[0]['lid_pts']) / dt), 'chk malos', T[-1]['lid_chk'])
print('IMU muestras/s', round((T[-1]['imu_n'] - T[0]['imu_n']) / dt), 'errores', T[-1]['imu_err'])
print('camara cam_ok', T[-1]['cam_ok'], 'B/s', round((T[-1]['cam_bytes'] - T[0]['cam_bytes']) / dt), 'perdidos', T[-1]['cam_lost'])
if L:
    sec = collections.defaultdict(list)
    for a, d in L[-1]: sec[int(a // 30) * 30].append(d)
    print('ultimo barrido: sector grados -> (dist min cm, puntos)', {k: (round(min(v)), len(v)) for k, v in sorted(sec.items())})
