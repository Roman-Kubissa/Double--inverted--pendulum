import time
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

from model import MAX_SPEED, PULLEY_RADIUS, build
from nmpc import NMPC, STEP

DT = 0.001
DURATION = 6.0
START = np.array([0.0, np.pi, np.pi, 0.0, 0.0, 0.0])


def rk4(f, s, a, dt):
    k1 = f(s, a)
    k2 = f(s + dt / 2 * k1, a)
    k3 = f(s + dt / 2 * k2, a)
    k4 = f(s + dt * k3, a)
    return s + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4)


def simulate(f, controller, s0):
    n = int(DURATION / DT)
    hold = round(STEP / DT)
    states = np.zeros((n, 6))
    accels = np.zeros(n)
    solve_times = []
    s = s0.copy()
    cmd = applied = 0.0
    for i in range(n):
        if i % hold == 0:
            applied = cmd
            start = time.perf_counter()
            cmd = controller(s)
            solve_times.append(time.perf_counter() - start)
        a = np.clip(applied, (-MAX_SPEED - s[3]) / DT, (MAX_SPEED - s[3]) / DT)
        states[i], accels[i] = s, a
        s = rk4(f, s, a, DT)
    return states, accels, np.array(solve_times)


if __name__ == "__main__":
    f, force = build()
    states, accels, solve_times = simulate(f, NMPC(), START)
    t = np.arange(len(accels)) * DT
    upright = np.abs(1 - np.cos(states[:, 1:3])).max(axis=1) < 1 - np.cos(np.radians(5))
    settled = t[np.argmax(upright & np.flip(np.cumprod(np.flip(upright))).astype(bool))]
    torque = max(abs(force(s, a)) for s, a in zip(states, accels)) * PULLEY_RADIUS

    print(f"upright within 5 deg from t = {settled:.2f} s")
    print(f"max |x| {np.abs(states[:, 0]).max():.3f} m, max |v| {np.abs(states[:, 3]).max():.2f} m/s, "
          f"max |a| {np.abs(accels).max():.1f} m/s^2, peak torque {torque:.3f} N*m")
    print(f"solve time: median {np.median(solve_times) * 1e3:.1f} ms, "
          f"max {solve_times.max() * 1e3:.1f} ms")

    fig, ax = plt.subplots(3, 1, sharex=True, figsize=(8, 7))
    ax[0].plot(t, states[:, 0])
    ax[0].set_ylabel("cart x (m)")
    ax[1].plot(t, np.degrees(states[:, 1]), label="link 1")
    ax[1].plot(t, np.degrees(states[:, 2]), label="link 2")
    ax[1].set_ylabel("angle (deg)")
    ax[1].legend()
    ax[2].plot(t, accels)
    ax[2].set_ylabel("cart accel (m/s^2)")
    ax[2].set_xlabel("time (s)")
    for axis in ax:
        axis.grid(True)
    fig.tight_layout()
    fig.savefig(Path(__file__).with_name("sim.png"), dpi=120)
    plt.show()
