from functools import lru_cache

import numpy as np
import sympy as sp

PARAMS = {
    "M": 0.1,
    "m1": 0.02,
    "m2": 0.02,
    "L1": 0.3,
    "L2": 0.3,
    "b1": 1e-4,
    "b2": 1e-4,
    "g": 9.81,
}

PULLEY_RADIUS = 30 * 0.002 / (2 * np.pi)
MAX_ACCEL = 30.0
MAX_SPEED = 1.5
TRACK_LIMIT = 0.4


@lru_cache
def derive():
    t = sp.symbols("t")
    M, m1, m2, L1, L2, b1, b2, g, F = sp.symbols("M m1 m2 L1 L2 b1 b2 g F")
    q = [sp.Function(n)(t) for n in ("x", "th1", "th2")]
    dq = [v.diff(t) for v in q]
    ddq = [v.diff(t) for v in dq]

    p1 = sp.Matrix([q[0] + L1 / 2 * sp.sin(q[1]), L1 / 2 * sp.cos(q[1])])
    p2 = sp.Matrix([
        q[0] + L1 * sp.sin(q[1]) + L2 / 2 * sp.sin(q[2]),
        L1 * sp.cos(q[1]) + L2 / 2 * sp.cos(q[2]),
    ])
    v1, v2 = p1.diff(t), p2.diff(t)

    T = (M * dq[0] ** 2 + m1 * v1.dot(v1) + m2 * v2.dot(v2)
         + m1 * L1 ** 2 / 12 * dq[1] ** 2 + m2 * L2 ** 2 / 12 * dq[2] ** 2) / 2
    V = g * (m1 * p1[1] + m2 * p2[1])
    L = T - V
    Q = [F, -b1 * dq[1] + b2 * (dq[2] - dq[1]), -b2 * (dq[2] - dq[1])]
    eqs = [L.diff(dq[i]).diff(t) - L.diff(q[i]) - Q[i] for i in range(3)]

    s = sp.symbols("x th1 th2 dx dth1 dth2")
    acc = sp.symbols("ddx ddth1 ddth2")
    pairs = list(zip(ddq, acc)) + list(zip(dq, s[3:])) + list(zip(q, s[:3]))
    eqs = [sp.expand(e.subs(pairs)) for e in eqs]
    return s, acc, F, eqs


def symbolic(params=PARAMS):
    s, acc, F, eqs = derive()
    a = sp.Symbol("a")
    values = {sp.Symbol(k): v for k, v in params.items()}
    eqs = [e.subs(values).subs(acc[0], a) for e in eqs]

    Mq, rhs = sp.linear_eq_to_matrix(eqs[1:], acc[1:])
    ang = Mq.LUsolve(rhs)
    f = sp.Matrix([s[3], s[4], s[5], a, ang[0], ang[1]])
    force = (eqs[0] + F).subs({acc[1]: ang[0], acc[2]: ang[1]})
    return s, a, f, force


def build(params=PARAMS):
    s, a, f, force = symbolic(params)
    f_fn = sp.lambdify([s, a], f, "numpy")
    force_fn = sp.lambdify([s, a], force, "numpy")

    def dynamics(state, u):
        return np.array(f_fn(state, u), dtype=float).ravel()

    def cart_force(state, u):
        return float(force_fn(state, u))

    return dynamics, cart_force
