"""Schaetzt aus dem Env-Log, wie stark die echte Kamera vom Surrogat abweicht (Latenz, Kameraversatz, Rauschen).

  GK_LOG_OBS=/tmp/obs_log.csv N=20 python3 eval_gazebo.py <modell.zip>   (Simulation laeuft)
  python3 analyze_latency.py /tmp/obs_log.csv
"""
import csv
import sys
import numpy as np
from goalkeeper_planner.goalkeeper_common import CameraModel

cam = CameraModel()
eps = {}
for r in csv.DictReader(open(sys.argv[1])):
    eps.setdefault(int(r["episode"]), []).append({k: float(v) for k, v in r.items()})
if "real_slide" not in next(iter(eps.values()))[0]:
    print("Log hat keine Spalte real_slide -> Env-Patch 4 einspielen und Log neu erzeugen"); raise SystemExit(1)


def evaluate(tau, use_real):
    e_nx, e_ny, e_nr, n = [], [], [], 0
    for rows in eps.values():
        t = np.array([r["elapsed"] for r in rows])
        bx = np.array([r["bx"] for r in rows]); by = np.array([r["by"] for r in rows]); bz = np.array([r["bz"] for r in rows])
        sv = np.array([r["slide"] for r in rows]); sr = np.array([r["real_slide"] for r in rows])
        ok = np.isfinite(bx) & (t > 0.0)
        for i in range(len(rows)):
            if not (rows[i]["vis"] > 0 and ok[i]) or t[i] - tau < 0.0:
                continue
            tt = t[i] - tau
            ball = (np.interp(tt, t[ok], bx[ok]), np.interp(tt, t[ok], by[ok]), np.interp(tt, t[ok], bz[ok]))
            cy = np.interp(tt, t, sr if use_real else sv)
            nx, ny, nr, vis = cam.project(ball, cy)
            if not vis:
                continue
            e_nx.append(rows[i]["nx"] - nx); e_ny.append(rows[i]["ny"] - ny)
            e_nr.append(rows[i]["nr"] / nr - 1.0); n += 1
    if n == 0:
        return None
    e_nx, e_ny, e_nr = map(np.array, (e_nx, e_ny, e_nr))
    return dict(n=n, mx=np.abs(e_nx).mean(), my=np.abs(e_ny).mean(), mr=np.abs(e_nr).mean(),
                bx=e_nx.mean(), by=e_ny.mean(), br=e_nr.mean(), sx=e_nx.std(), sy=e_ny.std(), sr=e_nr.std())


print("Kamera sitzt auf dem ECHTEN Chassis (real_slide) vs. auf dem virtuellen Keeper (slide):\n")
best = None
for use_real in (True, False):
    print("Kameraposition =", "real_slide" if use_real else "virtueller slide")
    print("  Latenz   |dnx|   |dny|  rel.nr-Fehler   n")
    for tau in np.arange(0.0, 0.2001, 0.02):
        r = evaluate(tau, use_real)
        if r is None:
            continue
        score = r["mx"] + r["my"] + 0.3 * r["mr"]
        if best is None or score < best[0]:
            best = (score, tau, use_real, r)
        print(f"  {tau:5.2f}s  {r['mx']:6.3f}  {r['my']:6.3f}   {r['mr']*100:6.1f}%      {r['n']}")
    print()
score, tau, use_real, r = best
print(f"Beste Uebereinstimmung: Latenz {tau:.2f} s, Kamera auf {'ECHTEM Chassis' if use_real else 'virtuellem Keeper'}")
print(f"  Restfehler (Std.abw.): nx {r['sx']:.3f}  ny {r['sy']:.3f}  nr {r['sr']*100:.1f}%   |  mittl. Versatz: nx {r['bx']:+.3f}  ny {r['by']:+.3f}  nr {r['br']*100:+.1f}%")
print("Zum Vergleich Surrogat-Annahmen: Latenz 0.06 s, Rauschen nx/ny 0.010, nr 5%")
