"""Fit the shooter slip factor k from real floor-landing shots.

Shoot at a fixed RPM from a fixed spot, measure where each ball first touches
the floor (horizontal distance from the FLYWHEEL SHAFT, in inches), list them
below, and run:  python tools/fit_k.py
"""
import math

# ================= EDIT THESE =================
BALL       = "nectar"     # "nectar" (3.6 in) or "pollen" (2.8 in)
RPM        = 4000         # encoder RPM when the ball leaves (or the setpoint, see note)
LANDINGS_IN = [100, 102, 99, 101, 100]   # floor landing distances from the shaft, inches (>= 5 shots)
HOOD_ANGLE = 20           # degrees: hood end angle above horizontal (launch = 90 - this)
# ==============================================

g, rho, Cd = 9.81, 1.2, 0.5
RW, H_SHAFT = 0.036, 0.292
BALLS = {"nectar": dict(m=0.0413, D=0.09144, Rh=0.1249),
         "pollen": dict(m=0.02495, D=0.07112, Rh=0.10458)}


def landing_x(v0, b, drag=True):
    """Horizontal position (m, shaft = 0) where the ball center descends to ball radius."""
    a = b["D"] / 2
    Kd = rho * Cd * math.pi * a * a / (2 * b["m"]) if drag else 0.0
    rc = (b["Rh"] + RW) / 2
    ph = math.radians(HOOD_ANGLE); th = math.pi / 2 - ph
    s = [-rc * math.cos(ph), H_SHAFT + rc * math.sin(ph), v0 * math.cos(th), v0 * math.sin(th)]

    def f(s):
        x, y, vx, vy = s; v = math.hypot(vx, vy)
        return [vx, vy, -Kd * v * vx, -Kd * v * vy - g]

    dt = 1e-3
    while True:
        k1 = f(s); k2 = f([p + dt / 2 * q for p, q in zip(s, k1)])
        k3 = f([p + dt / 2 * q for p, q in zip(s, k2)]); k4 = f([p + dt * q for p, q in zip(s, k3)])
        n = [p + dt / 6 * (a1 + 2 * a2 + 2 * a3 + a4) for p, a1, a2, a3, a4 in zip(s, k1, k2, k3, k4)]
        if n[3] < 0 and n[1] <= a:
            fr = (s[1] - a) / (s[1] - n[1])
            return s[0] + fr * (n[0] - s[0])
        s = n


def fit(X, b, drag):
    lo, hi = 0.5, 25.0
    for _ in range(50):
        mid = (lo + hi) / 2
        if landing_x(mid, b, drag) < X: lo = mid
        else: hi = mid
    v0 = (lo + hi) / 2
    return v0 / ((RPM * 2 * math.pi / 60) * RW), v0


b = BALLS[BALL]
X = sum(LANDINGS_IN) / len(LANDINGS_IN) * 0.0254
spread = (max(LANDINGS_IN) - min(LANDINGS_IN))
k_d, v_d = fit(X, b, True)
k_v, v_v = fit(X, b, False)
print(f"{BALL} @ {RPM} RPM, mean landing {X/0.0254:.1f} in from shaft (spread {spread:.1f} in)")
print(f"  USE THIS -> k = {k_d:.3f}  (exit speed {v_d:.2f} m/s, drag model, Cd = 0.5)")
print(f"  vacuum k = {k_v:.3f}  (for comparison only; do not aim with it)")
