import re
import sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

path = sys.argv[1]
out = sys.argv[2] if len(sys.argv) > 2 else "learning_curve.png"
ORACLE, CLASSIC = 81.5, 48.9
EVAL = float(sys.argv[3]) if len(sys.argv) > 3 else 72.4

steps, sr, rew = [], [], []
cur = {}
for line in open(path, errors="ignore"):
    m = re.match(r"\|\s+(\S+)\s+\|\s+(-?[\d.eE+-]+)\s+\|", line)
    if not m:
        continue
    k, v = m.group(1), float(m.group(2))
    cur[k] = v
    if k == "total_timesteps":
        steps.append(v)
        sr.append(cur.get("save_rate", np.nan) * 100)
        rew.append(cur.get("ep_rew_mean", np.nan))
steps, sr, rew = map(np.array, (steps, sr, rew))
if len(steps) == 0:
    raise SystemExit("No training data found in the log.")

SURF, TXT, TXT2, GRID, BLUE = "#ffffff", "#191919", "#666666", "#e6e6e6", "#257de0"


def style(ax):
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    for s in ("left", "bottom"):
        ax.spines[s].set_color(GRID)
    ax.tick_params(colors=TXT2, labelsize=11, length=0)
    ax.grid(True, color=GRID, lw=1)
    ax.set_axisbelow(True)


fig, (a, b) = plt.subplots(1, 2, figsize=(13.33, 5.6), dpi=200)
fig.patch.set_facecolor(SURF)
for ax in (a, b):
    style(ax)
x = steps / 1e6
box = dict(facecolor=SURF, edgecolor="none", pad=2.0)
a.plot(x, sr, color=BLUE, lw=2)
a.axhline(ORACLE, color=TXT2, lw=1)
a.text(x.max(), ORACLE + 1.5, f"Upper bound (oracle): {ORACLE:.1f} %", ha="right", va="bottom", color=TXT2, fontsize=10.5, bbox=box)
a.axhline(CLASSIC, color=TXT2, lw=1, alpha=0.5)
a.text(x.max(), CLASSIC + 1.5, f"Classical controller: {CLASSIC:.1f} %", ha="right", va="bottom", color=TXT2, fontsize=10.5, bbox=box)
ok = np.isfinite(sr)
if ok.any():
    a.scatter([x[ok][-1]], [sr[ok][-1]], s=70, color=BLUE, edgecolor=SURF, linewidth=2, zorder=5)
    a.text(x[ok][-1], sr[ok][-1] - 5, f"{sr[ok][-1]:.0f} %", ha="right", va="top", color=TXT, fontsize=13, fontweight="bold")
a.set_ylim(0, 100)
a.set_xlabel("Training steps [millions]", color=TXT2, fontsize=12)
a.set_ylabel("Saved shots [%] (last 1000)", color=TXT2, fontsize=12)
a.set_title("Save rate during training", loc="left", color=TXT, fontsize=14, fontweight="bold", pad=12)
b.plot(x, rew, color=BLUE, lw=2)
b.set_xlabel("Training steps [millions]", color=TXT2, fontsize=12)
b.set_ylabel("Mean reward per shot", color=TXT2, fontsize=12)
b.set_title("Reward", loc="left", color=TXT, fontsize=14, fontweight="bold", pad=12)
fig.suptitle("PPO learns in the surrogate: save rate rises from chance to near the upper bound",
             x=0.04, ha="left", y=0.985, color=TXT, fontsize=16, fontweight="bold")
fig.text(0.04, 0.02, f"Training curve includes exploration noise; deterministic evaluation after training: {EVAL:.1f} % (n = 2000)",
         color=TXT2, fontsize=9.5)
fig.tight_layout(rect=(0, 0.05, 1, 0.94))
fig.savefig(out, facecolor=SURF)
print("Saved:", out)
print("\nSteps [M] | Save rate [%] | Reward")
for i in np.linspace(0, len(x) - 1, min(10, len(x))).astype(int):
    print(f"{x[i]:9.2f} | {sr[i]:13.1f} | {rew[i]:6.2f}")
