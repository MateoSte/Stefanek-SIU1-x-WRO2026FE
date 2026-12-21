"""
Ackermann upravljanje za MG995 + LEGO Technic + kotaci s D-utorom
Generator dijelova (CadQuery). Sve mjere u mm.

Koordinatni sustav sklopa:  X = desno, Y = naprijed, Z = gore
Gornja ploha nosaca serva je na z = PLATE_T (donja ploha z = 0).
Servo stoji "naopako": tijelo iznad ploce, zupcanik (25T) gleda prema dolje,
a cijela poluga (ruka serva, spone, rukavci) je ispod ploce.

Pokretanje:  python3 ackermann_gen.py   -> mapa out/ (STL + STEP)
"""
import math, os
import cadquery as cq

# ---------------- PARAMETRI (mijenjaj ovdje) ----------------
KP          = 40.0    # pola razmaka osi zglobova (kingpin) -> razmak 80 mm
WHEELBASE   = 100.0   # razmak prednje i strazne osovine (za Ackermann kut)
ARM         = 16.0    # duljina ruke rukavca (zglob -> rupa spone)
R_HORN      = 12.0    # udaljenost rupa na ruci serva od osi zupcanika (po Y)
H_OFF       = 4.5     # bocni pomak rupa spona na ruci serva (+/-)

PLATE_T     = 5.0     # debljina ploce
LEGO_T      = 7.8     # debljina LEGO letvi (kao Technic beam)
LEGO_HOLE   = 4.9     # LEGO rupa (nominalno 4.8; 4.9 za PLA/PETG)
LEGO_CB     = 6.3     # upust za rub pina
LEGO_CB_D   = 0.8

# MG995
SERVO_L, SERVO_W = 40.7, 19.7
SPL_FROM_END     = 10.2   # os zupcanika od prednjeg kraja tijela
TAB_HOLE_L       = 48.4   # razmak rupa usica po duljini
TAB_HOLE_W       = 10.0   # razmak rupa usica poprijeko
TAB_TO_FACE      = 11.0   # od donje strane usica do lica serva (strana zupcanika)
SERVO_SCREW      = 2.6    # rupa za vijke iz kompleta serva (samourezni)

# 25T spline (MG995) – zracnost se proba test kuponom
SPL_TEETH  = 25
SPL_R_OUT  = 3.00   # radijus dna zuba u utoru
SPL_R_IN   = 2.72   # radijus vrha zuba u utoru
SPL_CLR    = 0.10   # dodatna zracnost na radijus
SPL_DEPTH  = 4.5

M3_FREE    = 3.3
NYLOC_NOTE = "M3 nyloc"

# Kotac (McQueen) – D-utor  >>> IZMJERITI POMICNOM MJERKOM <<<
D_DIA      = 5.0    # promjer D osovine (okrugli dio)
D_FLAT     = 4.0    # mjera od ravnine do suprotnog ruba (za dvostruki D: ravnina-ravnina)
DOUBLE_D   = False
WHEEL_HUB  = 8.0    # dubina glavine kotaca (koliko osovinica ulazi u kotac)
WHEEL_D    = 40.0   # promjer kotaca – samo za provjeru razmaka od tla

# Rukavac
SLEEVE_R   = 5.5
BOSS_LEN   = 14.0
BOSS_HW    = 7.0
Z_AXLE     = -8.0   # visina osi kotaca (u odnosu na donju plohu ploce)
COLLAR_T   = 3.2
SLOT_X0    = 6.5    # pocetak utora za prsten (od osi zgloba)

# ---------------- IZVEDENE VELICINE ----------------
TH        = math.atan(KP / WHEELBASE)          # Ackermann kut ruke
ARM_END   = (-ARM * math.sin(TH), -ARM * math.cos(TH))   # lokalno, desni rukavac
Y_TIP     = ARM_END[1]
X_ARM_END = KP + ARM_END[0]
Y_SPL     = Y_TIP - R_HORN                     # os zupcanika serva
TIE_LEN   = X_ARM_END - H_OFF                  # razmak rupa spone

Z_FACE    = PLATE_T - TAB_TO_FACE              # lice serva
HUB_H     = 8.0
Z_HUB_BOT = Z_FACE - 0.8 - HUB_H               # dno glavine ruke serva
ARM_T     = 4.0                                # debljina ruke serva i ruke rukavca
TIE_T     = 3.0
Z_TIE_TOP = Z_HUB_BOT - 0.5
Z_SLEEVE_TOP = -0.5

DC        = D_DIA + 4.5                        # promjer prstena
SLOT_HW   = DC / 2 + 0.35
SLOT_LEN  = COLLAR_T + 0.4
PIN_X0    = 3.8
PIN_X1    = BOSS_LEN + 0.5 + WHEEL_HUB
SERVO_FRONT = Y_SPL + SPL_FROM_END
SERVO_BACK  = SERVO_FRONT - SERVO_L
SERVO_YC    = (SERVO_FRONT + SERVO_BACK) / 2

LEGO_FRONT_Y = 4.0
LEGO_REAR_Y  = LEGO_FRONT_Y - 80.0             # 10 LEGO modula iza prednje letve


# ---------------- POMOCNE ----------------
def slot2d(wp, x, y, w, l):
    return wp.center(x, y).slot2D(l, w, 90)


def d_profile_pts(dia, flat, double, offset=0.0, n=96):
    """Tocke D profila (u ravnini), os u ishodistu. Ravnina je na +y (i -y za dvostruki)."""
    r = dia / 2 + offset
    if double:
        yt, yb = flat / 2 + offset, -(flat / 2 + offset)
    else:
        yt, yb = flat - dia / 2 + offset, -r - 1
    pts = []
    for i in range(n):
        a = 2 * math.pi * i / n
        x, y = r * math.cos(a), r * math.sin(a)
        y = max(min(y, yt), yb)
        pts.append((x, y))
    # ukloni duplikate
    out = []
    for p in pts:
        if not out or (abs(p[0] - out[-1][0]) > 1e-4 or abs(p[1] - out[-1][1]) > 1e-4):
            out.append(p)
    return out


def spline_pts(clr):
    pts = []
    for i in range(SPL_TEETH * 2):
        a = math.pi * i / SPL_TEETH
        r = (SPL_R_OUT if i % 2 == 0 else SPL_R_IN) + clr
        pts.append((r * math.cos(a), r * math.sin(a)))
    return pts


def lego_hole(solid, x, y, z0, z1):
    """Vertikalna LEGO rupa s upustima na obje strane."""
    h = z1 - z0
    cut = (cq.Workplane("XY").workplane(offset=z0).center(x, y).circle(LEGO_HOLE / 2).extrude(h)
           .union(cq.Workplane("XY").workplane(offset=z0).center(x, y).circle(LEGO_CB / 2).extrude(LEGO_CB_D))
           .union(cq.Workplane("XY").workplane(offset=z1 - LEGO_CB_D).center(x, y).circle(LEGO_CB / 2).extrude(LEGO_CB_D)))
    return solid.cut(cut)


# ---------------- DIJELOVI ----------------
def frame():
    zb = PLATE_T - LEGO_T     # dno debelih LEGO letvi
    # sredisnja ploca
    f = cq.Workplane("XY").center(0, (8 + LEGO_REAR_Y - 4) / 2).rect(32, 8 - (LEGO_REAR_Y - 4)).extrude(PLATE_T)
    # prednja i straznja LEGO letva (debele)
    f = f.union(cq.Workplane("XY").workplane(offset=zb).center(0, LEGO_FRONT_Y).rect(56, 8).extrude(LEGO_T))
    f = f.union(cq.Workplane("XY").workplane(offset=zb).center(0, LEGO_REAR_Y).rect(40, 8).extrude(LEGO_T))
    # usice za zglobove (veza letva -> zglob)
    for s in (-1, 1):
        ear = (cq.Workplane("XY").polyline([(s * 24, 0), (s * 24, 8), (s * (KP - 2), 6.8), (s * KP, -7), (s * 26, -4)]).close()
               .extrude(PLATE_T))
        ear = ear.union(cq.Workplane("XY").center(s * KP, 0).circle(7).extrude(PLATE_T))
        f = f.union(ear)
    try:
        f = f.edges("|Z").fillet(0.8)
    except Exception:
        pass
    # dzep za servo
    f = f.cut(cq.Workplane("XY").workplane(offset=-5).center(0, SERVO_YC)
              .rect(SERVO_W + 0.8, SERVO_L + 0.8).extrude(20))
    # rupe za vijke usica (izduzene +-1 mm)
    for sy in (-1, 1):
        for sx in (-1, 1):
            f = f.cut(cq.Workplane("XY").workplane(offset=-5)
                      .center(sx * TAB_HOLE_W / 2, SERVO_YC + sy * TAB_HOLE_L / 2)
                      .slot2D(SERVO_SCREW + 2.0, SERVO_SCREW, 90).extrude(20))
    # zglobovi
    for s in (-1, 1):
        f = f.cut(cq.Workplane("XY").workplane(offset=-5).center(s * KP, 0).circle(M3_FREE / 2).extrude(20))
    # LEGO rupe
    for i in range(-3, 4):
        f = lego_hole(f, i * 8, LEGO_FRONT_Y, zb, PLATE_T)
    for i in range(-2, 3):
        f = lego_hole(f, i * 8, LEGO_REAR_Y, zb, PLATE_T)
    return f


def servo_horn(clr=SPL_CLR):
    """Ruka na zupcaniku serva. Lokalno: dno glavine z=0, utor otvoren prema +z, ruka prema +y."""
    hub = cq.Workplane("XY").circle(6.8).extrude(HUB_H)
    arm = cq.Workplane("XY").center(0, R_HORN / 2).rect(9, R_HORN).extrude(ARM_T)
    bar = cq.Workplane("XY").center(0, R_HORN).slot2D(2 * H_OFF + 9, 9, 0).extrude(ARM_T)
    h = hub.union(arm).union(bar)
    # utor za 25T zupcanik
    h = h.cut(cq.Workplane("XY").workplane(offset=HUB_H - SPL_DEPTH).polyline(spline_pts(clr)).close().extrude(SPL_DEPTH + 1))
    # skosenje ulaza
    h = h.cut(cq.Workplane("XY").workplane(offset=HUB_H - 0.6).circle(SPL_R_OUT + clr + 0.35).extrude(1))
    # sredisnji vijak serva (M3)
    h = h.cut(cq.Workplane("XY").circle(1.65).extrude(HUB_H))
    # rupe za spone
    for s in (-1, 1):
        h = h.cut(cq.Workplane("XY").center(s * H_OFF, R_HORN).circle(M3_FREE / 2).extrude(ARM_T))
    return h


def knuckle(side=1):
    """Rukavac. Lokalno: os zgloba u (0,0), +x prema van, z kao u sklopu."""
    z0 = Z_HUB_BOT                     # dno rukavca = dno ruke serva (ista ravnina ruku)
    hgt = Z_SLEEVE_TOP - z0
    k = cq.Workplane("XY").workplane(offset=z0).circle(SLEEVE_R).extrude(hgt)
    # nosac osovinice
    boss = cq.Workplane("XY").workplane(offset=z0).center(BOSS_LEN / 2, 0).rect(BOSS_LEN, 2 * BOSS_HW).extrude(hgt)
    boss = boss.edges("|Z").fillet(2.0)
    k = k.union(boss)
    # ruka prema straznjoj osovini
    ex, ey = ARM_END
    L = ARM
    ang = math.degrees(math.atan2(ey, ex))
    arm = (cq.Workplane("XY").workplane(offset=z0).transformed(rotate=(0, 0, ang))
           .center(L / 2, 0).rect(L, 8).extrude(ARM_T))
    arm = arm.union(cq.Workplane("XY").workplane(offset=z0).center(ex, ey).circle(4).extrude(ARM_T))
    k = k.union(arm)
    k = k.cut(cq.Workplane("XY").workplane(offset=z0).center(ex, ey).circle(M3_FREE / 2).extrude(ARM_T))
    # zglob
    k = k.cut(cq.Workplane("XY").workplane(offset=z0 - 1).circle(M3_FREE / 2).extrude(hgt + 2))
    # rupa za osovinicu (teardrop za print bez potpore)
    r = D_DIA / 2 + 0.2
    tear = (cq.Workplane("YZ").workplane(offset=PIN_X0 - 0.3).center(0, Z_AXLE)
            .polyline([(r * math.cos(math.radians(a)), r * math.sin(math.radians(a))) for a in range(-225, 46, 5)]
                      + [(0, r * 1.414)]).close()
            .extrude(BOSS_LEN - PIN_X0 + 2))
    k = k.cut(tear)
    # utor za prsten (otvoren odozdo)
    k = k.cut(cq.Workplane("XY").workplane(offset=z0 - 1).center(SLOT_X0 + SLOT_LEN / 2, 0)
              .rect(SLOT_LEN, 2 * SLOT_HW).extrude(Z_AXLE + SLOT_HW - z0 + 1))
    if side < 0:
        k = k.mirror("YZ")
    return k


def tie_rod():
    t = cq.Workplane("XY").slot2D(TIE_LEN + 6.5, 6.5, 0).extrude(TIE_T)
    for s in (-1, 1):
        t = t.cut(cq.Workplane("XY").center(s * TIE_LEN / 2, 0).circle(M3_FREE / 2).extrude(TIE_T))
    return t


def d_pin(offset=0.0):
    """Osovinica s D profilom. Lokalno: os po X, od x=0, ravnina prema +y."""
    L = PIN_X1 - PIN_X0
    p = cq.Workplane("YZ").polyline(d_profile_pts(D_DIA, D_FLAT, DOUBLE_D, offset)).close().extrude(L)
    try:
        p = p.faces("<X or >X").chamfer(0.3)
    except Exception:
        pass
    return p


def collar():
    c = cq.Workplane("XY").circle(DC / 2).extrude(COLLAR_T)
    c = c.cut(cq.Workplane("XY").polyline(d_profile_pts(D_DIA, D_FLAT, DOUBLE_D, 0.12)).close().extrude(COLLAR_T))
    return c


def spline_test():
    """Tri glavine s razlicitom zracnoscu: 1, 2, 3 tockice = 0.00 / 0.10 / 0.20 mm."""
    out = None
    for i, c in enumerate((0.0, 0.10, 0.20)):
        h = cq.Workplane("XY").circle(6).extrude(6)
        h = h.cut(cq.Workplane("XY").workplane(offset=6 - SPL_DEPTH).polyline(spline_pts(c)).close().extrude(SPL_DEPTH + 1))
        h = h.cut(cq.Workplane("XY").circle(1.65).extrude(6))
        tab = cq.Workplane("XY").center(0, -9).rect(8, 8).extrude(2)
        for j in range(i + 1):
            tab = tab.cut(cq.Workplane("XY").workplane(offset=1.2).center((j - i / 2) * 2.4, -10).circle(0.7).extrude(1))
        h = h.union(tab).translate((i * 16, 0, 0))
        out = h if out is None else out.union(h)
    return out


# ---------------- SKLOP (za provjeru i prikaz) ----------------
def assembly(steer_deg=0.0):
    """Vraca listu (ime, solid) postavljenih u koordinate sklopa za zadani kut serva."""
    from linkage import solve
    sol = solve(steer_deg)
    parts = [("frame", frame())]
    horn = servo_horn().rotate((0, 0, 0), (0, 0, 1), sol["servo"]).translate((0, Y_SPL, Z_HUB_BOT))
    parts.append(("horn", horn))
    for s, key in ((1, "right"), (-1, "left")):
        k = knuckle(s).rotate((0, 0, 0), (0, 0, 1), sol[key]).translate((s * KP, 0, 0))
        parts.append((f"knuckle_{key}", k))
        # osovinica + prsten
        pin = d_pin().translate((PIN_X0, 0, Z_AXLE))
        col = (cq.Workplane("YZ").circle(DC / 2).extrude(COLLAR_T)).translate((SLOT_X0 + 0.2, 0, Z_AXLE))
        if s < 0:
            pin, col = pin.mirror("YZ"), col.mirror("YZ")
        for nm, o in (("pin", pin), ("collar", col)):
            parts.append((f"{nm}_{key}", o.rotate((0, 0, 0), (0, 0, 1), sol[key]).translate((s * KP, 0, 0))))
        # kotac (samo za prikaz)
        w = (cq.Workplane("YZ").workplane(offset=BOSS_LEN + 0.5).center(0, Z_AXLE).circle(WHEEL_D / 2).extrude(WHEEL_HUB + 6))
        if s < 0:
            w = w.mirror("YZ")
        parts.append((f"wheel_{key}", w.rotate((0, 0, 0), (0, 0, 1), sol[key]).translate((s * KP, 0, 0))))
        # spona
        a = sol[f"tie_{key}"]
        (x0, y0), (x1, y1) = a
        ang = math.degrees(math.atan2(y1 - y0, x1 - x0))
        t = tie_rod().rotate((0, 0, 0), (0, 0, 1), ang).translate(((x0 + x1) / 2, (y0 + y1) / 2, Z_TIE_TOP - TIE_T))
        parts.append((f"tie_{key}", t))
    # servo (kutija, samo za prikaz)
    sv = cq.Workplane("XY").workplane(offset=Z_FACE).center(0, SERVO_YC).rect(SERVO_W, SERVO_L).extrude(39)
    sv = sv.union(cq.Workplane("XY").workplane(offset=PLATE_T).center(0, SERVO_YC).rect(SERVO_W, 54).extrude(2.5))
    parts.append(("servo", sv))
    return parts


if __name__ == "__main__":
    import sys
    os.makedirs("out/step", exist_ok=True)
    os.makedirs("out/stl_raw", exist_ok=True)
    items = {
        "nosac_serva_LEGO": frame(),
        "ruka_serva_25T": servo_horn(),
        "rukavac_desni": knuckle(1),
        "rukavac_lijevi": knuckle(-1),
        "spona": tie_rod(),
        "osovinica_D_nominal": d_pin(0.0),
        "osovinica_D_uza": d_pin(-0.1),
        "osovinica_D_sira": d_pin(+0.1),
        "prsten_osovinice": collar(),
        "test_25T_zupcanik": spline_test(),
    }
    for name, obj in items.items():
        cq.exporters.export(obj, f"out/stl_raw/{name}.stl", tolerance=0.01, angularTolerance=0.1)
        cq.exporters.export(obj, f"out/step/{name}.step")
        bb = obj.val().BoundingBox()
        print(f"{name:24s} {bb.xlen:6.1f} x {bb.ylen:6.1f} x {bb.zlen:6.1f}")
    print(f"TH={math.degrees(TH):.2f} deg  TIE_LEN={TIE_LEN:.2f}  Y_SPL={Y_SPL:.2f}  Z_HUB_BOT={Z_HUB_BOT:.2f}")
