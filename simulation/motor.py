import numpy as np
import matplotlib.pyplot as plt

K = 1.667        # motor gain: rad/s per volt (12 V -> 20 rad/s)
TAU = 0.15       # motor response time (s)
V_MAX = 12.0     # supply limit (V)
REF = 15.0       # wanted wheel speed (rad/s)
KP, KI = 2.0, 8.0
dt, T = 0.001, 6.0

def simulate(use_pid):
    w, integ = 0.0, 0.0
    ts, ws = [], []
    for i in range(int(T / dt)):
        t = i * dt
        drag = 4.0 if t >= 3.0 else 0.0           # extra load hits at t = 3 s
        err = REF - w
        if use_pid:
            integ = np.clip(integ + err * dt, -V_MAX / KI, V_MAX / KI)
            u = KP * err + KI * integ
        else:
            u = REF / K                           # fixed voltage, no feedback
        u = np.clip(u, -V_MAX, V_MAX)
        w += (K * u - w - drag) / TAU * dt        # motor model
        ts.append(t); ws.append(w)
    return ts, ws

for use_pid, label, style in [(False, "no control", "r-"), (True, "PID", "g-")]:
    ts, ws = simulate(use_pid)
    print(f"{label:11s} speed at 2.9 s = {ws[2900]:.1f}   at 5.9 s = {ws[5900]:.1f}")
    plt.plot(ts, ws, style, label=label)

plt.axhline(REF, color="k", linestyle="--", label="wanted")
plt.axvline(3.0, color="gray", linestyle=":")
plt.xlabel("time (s)")
plt.ylabel("wheel speed (rad/s)")
plt.grid(True)
plt.legend()
plt.show()
