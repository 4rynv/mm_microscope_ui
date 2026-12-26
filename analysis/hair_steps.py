"""What the stage physically did while crossing a hair, from a trace CSV (Save CSV in the arrows window).
    .venv/bin/python analysis/hair_steps.py trace_....csv [hair_um]
The picture is scaled with the hair itself: the still periods before and after the crossing are one hair apart."""
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

path = sys.argv[1]
hair = float(sys.argv[2]) if len(sys.argv) > 2 else 50.0
d = np.genfromtxt(path, delimiter=",", names=True)
t, py = d["time_s"], d["picture_y_px"]
ey = (d["stage_y_mm"] - d["stage_y_mm"][0]) * 1000

# phases: still before, the crossing, still after
final = np.median(ey[t > t[-1] - 0.3 * (t[-1] - t[0])])
initial = np.median(ey[:20])
away = np.where(np.abs(ey - final) > 2.5)[0]
i_end = away[-1] + 1
i_start = np.where((np.abs(ey[:i_end] - initial) <= 1.5))[0][-1]
t_move = (t[i_start], t[i_end])
pre = (t > t_move[0] - 1.5) & (t <= t_move[0]) & (np.abs(ey - initial) < 3)
post = t > t_move[1] + 0.5

# picture delay behind the encoders (camera + transfer), from the crossing
g = np.arange(t_move[0] - 1, t_move[1] + 1, 0.01)
E = np.interp(g, t, ey)
lags = np.arange(0, 0.6, 0.01)
lag = lags[np.argmax([np.corrcoef(E, np.interp(g + L, t, py))[0, 1] for L in lags])]

# the hair as ruler
dpx = py[post].mean() - py[pre].mean()
um_px = hair / abs(dpx)
sign = np.sign(dpx * (ey[post].mean() - ey[pre].mean()))
pic = sign * (py - py[pre].mean()) * um_px + ey[pre].mean()
pic_t = t - lag  # picture moved back to when it happened

# the readout grid
qs = np.linspace(0.3, 2.0, 3401)
q = qs[np.argmax([abs(np.exp(2j * np.pi * ey / qq).mean()) for qq in qs])]
enc_cross = ey[post].mean() - ey[pre].mean()
steps_move = np.diff(ey[(t >= t_move[0]) & (t <= t_move[1])])
n_q = np.round(steps_move / q).astype(int)
speed = enc_cross / (t_move[1] - t_move[0])
rest_e = ey[post] - ey[post].mean()
rest_p = pic[post] - pic[post].mean()
drift_e = np.polyfit(t[post], ey[post], 1)[0] * 60
drift_p = np.polyfit(t[post], pic[post], 1)[0] * 60

fig = plt.figure(figsize=(13, 9.5))
fig.suptitle(f"Stage y crossing a {hair:g} um hair  ({path.split('/')[-1]}; picture scaled by the hair, "
             f"{um_px:.3f} um/px, and shifted {lag * 1000:.0f} ms earlier for the camera delay)", fontsize=11)

ax = fig.add_subplot(2, 2, 1)
ax.plot(t, ey, lw=0.9, label="encoders")
ax.plot(pic_t, pic, lw=0.7, alpha=0.75, label="picture")
ax.axvspan(*t_move, color="tab:green", alpha=0.08)
ax.annotate(f"crossing: {enc_cross:.1f} um in {t_move[1] - t_move[0]:.1f} s", ((t_move[0] + t_move[1]) / 2, ey[post].mean() / 2),
            ha="center", fontsize=8, color="tab:green")
kick = np.argmax(np.abs(np.diff(ey)))
if np.abs(np.diff(ey)).max() > 10:
    ax.annotate(f"knock: {np.ptp(ey[max(0, kick - 3):kick + 6]):.0f} um and back in "
                f"{(t[min(len(t) - 1, kick + 4)] - t[kick]):.2f} s", (t[kick], ey[kick:kick + 3].max()),
                xytext=(t[kick] + 3, ey.max() * 0.9), fontsize=8, arrowprops=dict(arrowstyle="->", lw=0.6))
ax.set_xlabel("time, s")
ax.set_ylabel("y, um")
ax.set_title("A. The whole record: knock, crossing, holding")
ax.legend(fontsize=8)
ax.grid(alpha=0.3)

ax = fig.add_subplot(2, 2, 2)
sel = (t >= t_move[0] - 0.5) & (t <= t_move[1] + 0.5)
sel_p = (pic_t >= t_move[0] - 0.5) & (pic_t <= t_move[1] + 0.5)
ax.step(t[sel], ey[sel], where="post", lw=1.1, label=f"encoders (moves in {q:.2f} um increments)")
ax.plot(pic_t[sel_p], pic[sel_p], ".-", ms=2.5, lw=0.5, alpha=0.8, label="picture")
ax.set_xlabel("time, s")
ax.set_ylabel("y, um")
ax.set_title(f"B. The crossing: {speed:.1f} um/s, in pushes with pauses")
ax.legend(fontsize=8)
ax.grid(alpha=0.3)

ax = fig.add_subplot(2, 2, 3)
vals, cnt = np.unique(n_q, return_counts=True)
ax.bar(vals * q, cnt, width=q * 0.5, color="tab:blue")
for x, c in zip(vals * q, cnt):
    ax.text(x, c, f"{c / cnt.sum() * 100:.0f} %", ha="center", va="bottom", fontsize=8)
ax.set_xlabel(f"change of the encoder reading in one sample ({np.median(np.diff(t)) * 1000:.0f} ms), um")
ax.set_ylabel("samples during the crossing")
ax.set_title(f"C. During the crossing: one {q:.2f} um increment every ~{q / (speed * np.median(np.diff(t))):.1f} samples")
ax.grid(alpha=0.3)

ax = fig.add_subplot(2, 2, 4)
bins = np.arange(-4, 4.01, 0.25)
ax.hist(rest_p, bins=bins, alpha=0.6, label=f"picture: sd {rest_p.std():.2f} um")
lv, lc = np.unique(np.round(rest_e / q) * q, return_counts=True)
ax.bar(lv, lc, width=0.12, color="tab:red", label=f"encoders: {len(lv)} levels {q:.2f} um apart")
ax.set_xlabel("y while holding, um from the mean")
ax.set_ylabel("samples")
ax.set_title(f"D. Holding {t[post][-1] - t[post][0]:.0f} s: drift picture {drift_p:+.1f}, encoders {drift_e:+.1f} um/min")
ax.legend(fontsize=8)
ax.grid(alpha=0.3)

plt.tight_layout()
out = path.rsplit(".", 1)[0] + "_steps.png"
plt.savefig(out, dpi=110)
print(f"crossing {enc_cross:.2f} um by the encoders = {abs(dpx):.2f} px -> {um_px:.3f} um/px; speed {speed:.2f} um/s; "
      f"increment {q:.3f} um; per-sample changes {dict(zip(vals.tolist(), (cnt / cnt.sum()).round(2).tolist()))}; "
      f"camera delay {lag * 1000:.0f} ms; holding: picture sd {rest_p.std():.2f} um, encoder levels {dict(zip(np.round(lv, 2).tolist(), lc.tolist()))}; "
      f"drift picture {drift_p:+.2f} enc {drift_e:+.2f} um/min")
print(out)
