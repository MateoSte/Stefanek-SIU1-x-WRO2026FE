import os, math, numpy as np, trimesh, cadquery as cq, ackermann_gen as g
os.makedirs("out/stl", exist_ok=True)
def to_mesh(obj):
    cq.exporters.export(obj, "/tmp/_e.stl", tolerance=0.01, angularTolerance=0.1)
    return trimesh.load("/tmp/_e.stl")
def place(m):
    m = m.copy(); b = m.bounds
    m.apply_translation([-(b[0][0]+b[1][0])/2, -(b[0][1]+b[1][1])/2, -b[0][2]]); return m
R = trimesh.transformations.rotation_matrix
parts = {
 "01_nosac_serva_LEGO":  (g.frame(), R(math.pi,[1,0,0])),            # gornja ploha na podlogu
 "02_ruka_serva_25T":    (g.servo_horn(), None),
 "03_rukavac_lijevi":    (g.knuckle(-1), None),
 "04_rukavac_desni":     (g.knuckle(1), None),
 "05_spona":             (g.tie_rod(), None),
 "06_osovinica_D_nominal": (g.d_pin(0.0), R(math.pi,[1,0,0])),   # na ravninu D
 "07_osovinica_D_uza":   (g.d_pin(-0.1), R(math.pi,[1,0,0])),
 "08_osovinica_D_sira":  (g.d_pin(0.1), R(math.pi,[1,0,0])),
 "09_prsten_osovinice":  (g.collar(), None),
 "00_test_25T_zupcanik": (g.spline_test(), None),
}
M = {}
for n,(o,T) in parts.items():
    m = to_mesh(o)
    if T is not None: m.apply_transform(T)
    m = place(m); M[n]=m
    m.export(f"out/stl/{n}.stl")
    print(f"{n:26s} {m.extents.round(1)}  watertight={m.is_watertight}  V={m.volume/1000:.1f} cm3")
def plate(items, fn):
    sc = trimesh.Scene(); 
    for n,(x,y) in items:
        m = M[n].copy(); m.apply_translation([x+128, y+128, 0]); sc.add_geometry(m, node_name=n+f"_{x}_{y}", geom_name=n+f"_{x}_{y}")
    sc.export(fn); print("->", fn)
# Ploca 1: test (zupcanik + 3 varijante osovinice + 2 prstena)
plate([("00_test_25T_zupcanik",(0,0)),("06_osovinica_D_nominal",(-10,25)),("07_osovinica_D_uza",(-10,35)),
       ("08_osovinica_D_sira",(-10,45)),("09_prsten_osovinice",(15,30)),("09_prsten_osovinice",(15,44))], "out/1_TEST_ploca.3mf")
# Ploca 2: glavni dijelovi
plate([("01_nosac_serva_LEGO",(0,15)),("02_ruka_serva_25T",(-30,-55)),("03_rukavac_lijevi",(0,-55)),("04_rukavac_desni",(30,-55)),
       ("05_spona",(-20,-80)),("05_spona",(25,-80)),("06_osovinica_D_nominal",(65,-50)),("06_osovinica_D_nominal",(65,-62)),
       ("09_prsten_osovinice",(65,-80)),("09_prsten_osovinice",(80,-80))], "out/2_GLAVNI_dijelovi.3mf")
