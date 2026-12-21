"""Rjesavanje poluge: kut serva -> kutovi lijevog i desnog kotaca (pozitivno = CCW gledano odozgo = skretanje lijevo)."""
import math
import ackermann_gen as g


def rot(p, a):
    c, s = math.cos(a), math.sin(a)
    return (p[0] * c - p[1] * s, p[0] * s + p[1] * c)


def horn_holes(phi):
    out = []
    for s in (1, -1):
        h = rot((s * g.H_OFF, g.R_HORN), phi)
        out.append((h[0], g.Y_SPL + h[1]))
    return out  # [desna, lijeva]


def arm_end(side, psi):
    ex, ey = g.ARM_END
    local = (side * ex, ey)
    p = rot(local, psi)
    return (side * g.KP + p[0], p[1])


def solve_knuckle(side, hole):
    f = lambda psi: math.dist(arm_end(side, psi), hole) - g.TIE_LEN
    # trazi korijen blizu nule
    lo, hi = -1.2, 1.2
    xs = [lo + i * (hi - lo) / 480 for i in range(481)]
    best = None
    for a, b in zip(xs, xs[1:]):
        if f(a) * f(b) <= 0:
            for _ in range(60):
                m = (a + b) / 2
                if f(a) * f(m) <= 0:
                    b = m
                else:
                    a = m
            r = (a + b) / 2
            if best is None or abs(r) < abs(best):
                best = r
    return best


def solve(servo_deg):
    phi = math.radians(servo_deg)
    hr, hl = horn_holes(phi)
    pr = solve_knuckle(1, hr)
    pl = solve_knuckle(-1, hl)
    return {
        "servo": servo_deg,
        "right": math.degrees(pr), "left": math.degrees(pl),
        "tie_right": (hr, arm_end(1, pr)), "tie_left": (hl, arm_end(-1, pl)),
    }


def table(step=5, maxdeg=40):
    rows = []
    for sd in range(0, maxdeg + 1, step):
        try:
            s = solve(-sd)      # servo CW -> skretanje lijevo
        except TypeError:
            rows.append((sd, None, None, None, None, None)); continue
        L, R = s["left"], s["right"]
        di, do = L, R           # lijevi = unutarnji
        if di is None or do is None or di <= 0.01:
            rows.append((sd, L, R, None, None, None))
            continue
        cot_o_ideal = 1 / math.tan(math.radians(di)) + 2 * g.KP / g.WHEELBASE
        do_ideal = math.degrees(math.atan(1 / cot_o_ideal))
        R_center = g.WHEELBASE / math.tan(math.radians(di)) + g.KP   # do sredine straznje osovine
        rows.append((sd, L, R, do_ideal, R_center, do - do_ideal))
    return rows


if __name__ == "__main__":
    print(f"{'servo':>6} {'lijevi':>8} {'desni':>8} {'desni_ideal':>12} {'greska':>7} {'R_sredina':>10}")
    for sd, L, R, di, Rc, err in table():
        if L is None:
            print(f"{sd:6d}   (mrtva tocka poluge)")
        elif di is None:
            print(f"{sd:6d} {L:8.2f} {R:8.2f}")
        else:
            print(f"{sd:6d} {L:8.2f} {R:8.2f} {di:12.2f} {err:7.2f} {Rc:10.0f}")
    # simetrija
    for sd in (20, -20):
        s = solve(sd); print(sd, round(s["left"], 2), round(s["right"], 2))
