"""Host-side: plot the SHOWCASE CSV block from a motion_limits.py run log.

usage: python plot_showcase.py <run_log.txt> <out.png>
"""
import sys
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

log, out = sys.argv[1], sys.argv[2]
t, pos, vel, cmd = [], [], [], []
for line in open(log):
    if line.startswith("CSV,"):
        a = line.strip().split(",")[1:]
        t.append(float(a[0])); pos.append(float(a[1])); vel.append(float(a[2])); cmd.append(float(a[3]))

# commanded velocity from commanded position (central difference)
cv = [0.0] * len(t)
for i in range(1, len(t) - 1):
    dt = (t[i + 1] - t[i - 1]) / 1000
    cv[i] = (cmd[i + 1] - cmd[i - 1]) / dt if dt > 0 else 0.0
err_deg = [(p - c) * 360 for p, c in zip(pos, cmd)]

fig, ax = plt.subplots(3, 1, figsize=(10, 9), sharex=True)
ax[0].plot(t, cmd, label="commanded", lw=2, color="0.6")
ax[0].plot(t, pos, label="encoder", lw=1, color="C0")
ax[0].set_ylabel("position (rev)"); ax[0].legend(); ax[0].grid(alpha=.3)
ax[1].plot(t, cv, label="commanded", lw=2, color="0.6")
ax[1].plot(t, vel, label="encoder", lw=1, color="C1")
ax[1].set_ylabel("velocity (rev/s)"); ax[1].legend(); ax[1].grid(alpha=.3)
ax[2].plot(t, err_deg, color="C3", lw=1)
ax[2].set_ylabel("encoder - cmd (deg)"); ax[2].set_xlabel("time (ms)"); ax[2].grid(alpha=.3)
fig.suptitle("step_servo: 35 rev/s (2100 RPM) move, 300 rev/s^2, SpreadCycle, 0.5 A RMS, 15 V")
fig.tight_layout()
fig.savefig(out, dpi=120)
print("wrote", out, len(t), "points")
