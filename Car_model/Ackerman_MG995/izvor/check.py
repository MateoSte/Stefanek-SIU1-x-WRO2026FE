import itertools, ackermann_gen as g
skip = {("pin","knuckle"),("collar","knuckle"),("collar","pin"),("pin","wheel"),("frame","servo")}
def base(n): return n.split("_")[0]
for ang in (0, 30, -30):
    parts = g.assembly(ang)
    print("servo", ang)
    for (a, A), (b, B) in itertools.combinations(parts, 2):
        key = tuple(sorted((base(a), base(b))))
        if key in skip or tuple(reversed(key)) in skip: continue
        try:
            v = A.intersect(B).val().Volume()
        except Exception as e:
            v = 0
        if v > 0.01: print(f"  SUDAR {a} x {b}: {v:.2f} mm3")
    zmin = min(p.val().BoundingBox().zmin for n,p in parts if not n.startswith("wheel"))
    print("  najniza tocka (bez kotaca i vijaka):", round(zmin,2), " tlo:", g.Z_AXLE - g.WHEEL_D/2)
