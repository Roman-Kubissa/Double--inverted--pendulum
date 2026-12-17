import hashlib
import os
import subprocess
from pathlib import Path

import casadi as ca
import numpy as np
import sympy as sp

from model import MAX_ACCEL, MAX_SPEED, PARAMS, TRACK_LIMIT, symbolic

HORIZON = 60
STEP = 0.025
MAX_ITER = 10
WEIGHTS = {"x": 10.0, "th": 20.0, "v": 0.5, "w": 0.05, "a": 0.01}
TERMINAL = 10.0
BUILD_DIR = Path(__file__).with_name("build")


def cost(s, a=0.0):
    w = WEIGHTS
    return (w["x"] * s[0] ** 2
            + w["th"] * (2 - ca.cos(s[1]) - ca.cos(s[2]))
            + w["v"] * s[3] ** 2
            + w["w"] * (s[4] ** 2 + s[5] ** 2)
            + w["a"] * a ** 2)


def discrete_dynamics(params):
    s, a, f, _ = symbolic(params)
    fn = sp.lambdify([s, a], list(f), modules=[{"sin": ca.sin, "cos": ca.cos}])
    x = ca.SX.sym("x", 6)
    u = ca.SX.sym("u")
    xdot = ca.Function("xdot", [x, u], [ca.vertcat(*fn(ca.vertsplit(x), u))])
    k1 = xdot(x, u)
    k2 = xdot(x + STEP / 2 * k1, u)
    k3 = xdot(x + STEP / 2 * k2, u)
    k4 = xdot(x + STEP * k3, u)
    return ca.Function("step", [x, u], [x + STEP / 6 * (k1 + 2 * k2 + 2 * k3 + k4)])


def compile_nlp(solver, key):
    BUILD_DIR.mkdir(exist_ok=True)
    lib = BUILD_DIR / f"nmpc_{key}{'.dll' if os.name == 'nt' else '.so'}"
    if not lib.exists():
        src = BUILD_DIR / f"nmpc_{key}.c"
        print(f"compiling {src.name}, this takes a minute the first time")
        solver.generate_dependencies(src.name)
        Path(src.name).replace(src)
        subprocess.run(["gcc", "-O2", "-fPIC", "-shared", str(src), "-o", str(lib), "-lm"], check=True)
    return str(lib)


class NMPC:
    def __init__(self, params=PARAMS):
        self.step = discrete_dynamics(params)
        xs, us = ca.SX.sym("x", 6), ca.SX.sym("u")
        stage = ca.Function("stage", [xs, us], [cost(xs, us) * STEP])
        p = ca.MX.sym("p", 6)
        X = [ca.MX.sym(f"x{k}", 6) for k in range(HORIZON + 1)]
        U = [ca.MX.sym(f"u{k}") for k in range(HORIZON)]
        w, g, lbg, ubg, ng = [], [], [], [], []
        J = TERMINAL * cost(X[-1])

        def constrain(expr, lo, hi):
            g.append(expr)
            lbg.extend([lo] * expr.numel())
            ubg.extend([hi] * expr.numel())
            return expr.numel()

        for k in range(HORIZON + 1):
            w.append(X[k])
            if k < HORIZON:
                w.append(U[k])
                constrain(X[k + 1] - self.step(X[k], U[k]), 0.0, 0.0)
                J += stage(X[k], U[k])
            if k == 0:
                n = constrain(X[0] - p, 0.0, 0.0)
            else:
                n = constrain(X[k][3], -MAX_SPEED, MAX_SPEED)
                n += constrain(X[k][0], -TRACK_LIMIT, TRACK_LIMIT)
            if k < HORIZON:
                n += constrain(U[k], -MAX_ACCEL, MAX_ACCEL)
            ng.append(n)

        opts = {
            "structure_detection": "manual",
            "N": HORIZON,
            "nx": [6] * (HORIZON + 1),
            "nu": [1] * HORIZON + [0],
            "ng": ng,
            "print_time": False,
            "fatrop": {"print_level": 0, "max_iter": MAX_ITER},
        }
        nlp = {"x": ca.vertcat(*w), "p": p, "f": J, "g": ca.vertcat(*g)}
        solver = ca.nlpsol("nmpc", "fatrop", nlp, opts)
        key = hashlib.md5(repr((params, WEIGHTS, TERMINAL, HORIZON, STEP,
                                MAX_ACCEL, MAX_SPEED, TRACK_LIMIT)).encode()).hexdigest()[:8]
        self.solver = ca.nlpsol("nmpc", "fatrop", compile_nlp(solver, key), opts)
        self.lbg, self.ubg = ca.DM(lbg), ca.DM(ubg)
        self.guess = None
        self.u = 0.0

    def __call__(self, state):
        state = np.array(self.step(state, self.u)).ravel()
        if self.guess is None:
            self.guess = np.append(np.tile(np.append(state, 1.0), HORIZON), state)
        sol = self.solver(x0=self.guess, p=state, lbg=self.lbg, ubg=self.ubg)
        w = np.array(sol["x"]).ravel()
        self.guess = np.concatenate([w[7:], w[-7:]])
        self.u = float(np.clip(w[6], -MAX_ACCEL, MAX_ACCEL))
        return self.u
