"""Vergleicht die echte Kamera-Erkennung (aus Gazebo) mit dem Pinhole-Modell des Surrogats.

1) In Gazebo ein paar Schuesse loggen:
     GK_LOG_OBS=/tmp/obs_log.csv N=10 python3 eval_gazebo.py <modell.zip>
2) Auswerten:
     python3 check_camera_model.py /tmp/obs_log.csv
Wenn die Fehler gross sind: CameraModel-Werte in goalkeeper_common.py anpassen
(cam_x, cam_z, hfov, follows_keeper, y_sign) und Skript erneut laufen lassen.
"""
import csv
import sys
import numpy as np
from goalkeeper_planner.goalkeeper_common import CameraModel

rows = list(csv.DictReader(open(sys.argv[1])))
cam = CameraModel()
err, n_vis_real, n_vis_model = [], 0, 0
shown = 0
for r in rows:
    ball = (float(r["bx"]), float(r["by"]), float(r["bz"]))
    if not np.all(np.isfinite(ball)):
        continue
    pred = cam.project(ball, float(r["slide"]))
    real = (float(r["nx"]), float(r["ny"]), float(r["nr"]), bool(int(r["vis"])))
    n_vis_real += real[3]; n_vis_model += pred[3]
    if real[3] and pred[3]:
        err.append([abs(real[0] - pred[0]), abs(real[1] - pred[1]), abs(real[2] - pred[2]) / max(real[2], 1e-6)])
        if shown < 6 and int(r["step"]) % 3 == 0:
            print(f"ep{r['episode']} step{r['step']}: real nx,ny,nr=({real[0]:.3f},{real[1]:.3f},{real[2]:.4f}) "
                  f"modell=({pred[0]:.3f},{pred[1]:.3f},{pred[2]:.4f})")
            shown += 1
err = np.array(err)
print(f"\nSichtbar real: {n_vis_real}, im Modell: {n_vis_model}, beide: {len(err)}")
if len(err):
    print(f"mittl. |dnx|={err[:,0].mean():.3f}  |dny|={err[:,1].mean():.3f}  rel. Fehler nr={err[:,2].mean()*100:.1f}%")
    print("Faustregel: nx/ny < 0.05 und nr < 15% -> Modell passt gut genug (Domain Randomization deckt den Rest ab).")
