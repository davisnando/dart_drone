"""Wing sections for the all-moving wing halves (Re ~60-90k: 10-13 m/s, 90-120 mm chord).

A (V-tail on):  NACA 3409 - 3% camber at 40%, 9% thick. Thin and gently cambered, which is what works
                at this Reynolds number; 9% leaves room for the 4 mm spar at 25% chord even at the 90 mm tip.
B (V-tail off): 9% thick reflexed section (S-shaped mean line) for the tailless plank, Cm0 ~ +0.02.

Coordinates are in chord fractions, x from the leading edge. pts() returns one closed loop
(upper TE -> LE -> lower TE) with a fixed number of points, so sections can be lofted.
"""
import math

N = 60   # points per surface


def _x(i):
    b = math.pi * i / N
    return 0.5 * (1 - math.cos(b))      # cosine spacing, dense at LE and TE


def thickness(x, t):
    # NACA 4-digit thickness, finite (~0.1% c) trailing edge: cuttable with a hot wire
    return 5 * t * (0.2969 * math.sqrt(x) - 0.1260 * x - 0.3516 * x**2 + 0.2843 * x**3 - 0.1015 * x**4)


def camber_naca(x, m=0.03, p=0.4):
    if x < p:
        return m / p**2 * (2 * p * x - x**2), 2 * m / p**2 * (p - x)
    return m / (1 - p)**2 * (1 - 2 * p + 2 * p * x - x**2), 2 * m / (1 - p)**2 * (p - x)


REFLEX_K, REFLEX_R = 0.15, 0.70


def camber_reflex(x, k=REFLEX_K, r=REFLEX_R):
    # z = k x (1 - x)(r - x): positive ahead of r, slightly below the chord behind it -> TE turned up
    z = k * x * (1 - x) * (r - x)
    dz = k * ((1 - 2 * x) * (r - x) - x * (1 - x))
    return z, dz


SECTIONS = {
    "A": dict(name="NACA 3409", t=0.09, camber=camber_naca),
    "B": dict(name="9% reflex (S mean line)", t=0.09, camber=camber_reflex),
    "T": dict(name="NACA 0008", t=0.08, camber=lambda x: (0.0, 0.0)),   # V-tail and fin
}


def pts_inner(kind, chord, t, inset, n=N):
    """Inner loop of a shell of wall `inset` (mm): thickness reduced, ends cut where it gets too thin."""
    s = SECTIONS[kind]
    ok = [i / 400 for i in range(1, 400) if thickness(i / 400, t) * chord - inset > 0.3]
    xa, xb = ok[0], ok[-1]
    up, lo = [], []
    for i in range(n + 1):
        x = xa + (xb - xa) * 0.5 * (1 - math.cos(math.pi * i / n))
        zc = s["camber"](x)[0]
        h = thickness(x, t) - inset / chord
        h = max(h, 0.3 / chord)
        up.append((x, zc + h))
        lo.append((x, zc - h))
    return list(reversed(up)) + lo[1:]


def pts(kind="A", t=None):
    s = SECTIONS[kind]
    t = s["t"] if t is None else t
    up, lo = [], []
    for i in range(N + 1):
        x = _x(i)
        zc, dz = s["camber"](x)
        yt = thickness(x, t)
        th = math.atan(dz)
        up.append((x - yt * math.sin(th), zc + yt * math.cos(th)))
        lo.append((x + yt * math.sin(th), zc - yt * math.cos(th)))
    return list(reversed(up)) + lo[1:]


def thin_airfoil(kind="A", n=2000):
    """Zero-lift angle (deg) and Cm about c/4 from thin-airfoil theory."""
    cam = SECTIONS[kind]["camber"]
    a1 = a2 = al0 = 0.0
    for i in range(n):
        th = math.pi * (i + 0.5) / n
        dz = cam(0.5 * (1 - math.cos(th)))[1]
        d = math.pi / n
        al0 += -dz * (math.cos(th) - 1) * d / math.pi
        a1 += 2 / math.pi * dz * math.cos(th) * d
        a2 += 2 / math.pi * dz * math.cos(2 * th) * d
    return math.degrees(al0), math.pi / 4 * (a2 - a1)


def camber_at(kind, x):
    return SECTIONS[kind]["camber"](x)[0]


if __name__ == "__main__":
    for k in SECTIONS:
        a0, cm = thin_airfoil(k)
        zmax = max(SECTIONS[k]["camber"](_x(i))[0] for i in range(N + 1))
        print(k, SECTIONS[k]["name"], f"alpha_L0 {a0:.2f} deg, Cm_c/4 {cm:+.3f}, max camber {zmax*100:.1f}%")
