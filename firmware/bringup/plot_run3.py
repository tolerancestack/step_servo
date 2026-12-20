"""Host-side: plot motion_limits3.py results.

usage: python plot_run3.py <run3_log.txt> <out_limits.png> <out_showcase.png>
"""
import sys
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

log, out_lim, out_show = sys.argv[1], sys.argv[2], sys.argv[3]
TOP = 32000
data = {}           # V -> list of (amps, amax, dmax)
show_hdr = None
t, pos, cmd = [], [], []
for line in open(log):
    line = line.strip()
    if line.startswith("SUM,"):
        _, irun, amps, V, amax, dmax, _ = line.split(",")
        data.setdefault(int(V), []).append((float(amps), int(amax), int(dmax)))
    elif line.startswith("SHOWHDR,"):
        show_hdr = line.split(",")[1:]
    elif line.startswith("CSV,"):
        a = line.split(",")[1:]
        t.append(float(a[0])); pos.append(float(a[1])); cmd.append(float(a[2]))

# ---- limits vs current
fig, ax = plt.subplots(1, 2, figsize=(12, 4.8), sharey=True)
for j, key in enumerate(("accel", "decel")):
    for V, rows in sorted(data.items()):
        x = [r[0] for r in rows]
        y = [r[1 + j] for r in rows]
        ln, = ax[j].plot(x, y, "o-", label="to/from %d rev/s (%d RPM)" % (V, V * 60))
        cap = [(xi, yi) for xi, yi in zip(x, y) if yi >= TOP]
        if cap:
            ax[j].plot([c[0] for c in cap], [c[1] for c in cap], "^", ms=12, color=ln.get_color(),
                       label="  ^ = passed top of range")
    ax[j].set_title("max sustained %s" % key)
    ax[j].set_xlabel("coil current (A RMS)")
    ax[j].grid(alpha=.3)
    ax[j].legend(fontsize=8)
ax[0].set_ylabel("rev/s$^2$ (last PASS)")
fig.suptitle("step_servo: SpreadCycle accel/decel limits vs current (15 V, unloaded 17HS15-1704S)")
fig.tight_layout()
fig.savefig(out_lim, dpi=120)
print("wrote", out_lim)

# ---- showcase
if t:
    sm = 6
    vel = [0.0] * len(t)
    cv = [0.0] * len(t)
    for i in range(sm, len(t) - sm):
        dt = (t[i + sm] - t[i - sm]) / 1000
        vel[i] = (pos[i + sm] - pos[i - sm]) / dt
        cv[i] = (cmd[i + sm] - cmd[i - sm]) / dt
    err = [(p - c) * 360 for p, c in zip(pos, cmd)]
    fig, ax = plt.subplots(3, 1, figsize=(10, 9), sharex=True)
    ax[0].plot(t, cmd, lw=2, color="0.6", label="commanded")
    ax[0].plot(t, pos, lw=1, color="C0", label="encoder")
    ax[0].set_ylabel("position (rev)"); ax[0].legend(); ax[0].grid(alpha=.3)
    ax[1].plot(t, cv, lw=2, color="0.6", label="commanded")
    ax[1].plot(t, vel, lw=1, color="C1", label="encoder")
    ax[1].set_ylabel("velocity (rev/s)"); ax[1].legend(); ax[1].grid(alpha=.3)
    ax[2].plot(t, err, lw=1, color="C3")
    ax[2].set_ylabel("encoder - cmd (deg)"); ax[2].set_xlabel("time (ms)"); ax[2].grid(alpha=.3)
    irun, amps, vs, a, d, res = show_hdr
    fig.suptitle("step_servo showcase: 0 -> %s rev/s (%d RPM) -> 0, accel %s / decel %s rev/s^2, %s A RMS [%s]"
                 % (vs, int(vs) * 60, a, d, amps, res))
    fig.tight_layout()
    fig.savefig(out_show, dpi=120)
    print("wrote", out_show)
