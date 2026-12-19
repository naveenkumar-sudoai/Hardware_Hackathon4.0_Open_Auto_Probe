# Run from the project folder: freecad.cmd tools/head_hulls.py
# Outlines (seen from above) of arm A's head parts, in the left distal link's frame:
# origin at the head pivot P (0, 115), x along the link from the left elbow to P.
# Writes cad/head_hulls.json, used for the collision model in ui/js/geometry.js and src/kinematics.h.
import FreeCAD, Import, os, json, math
doc = FreeCAD.newDocument('a')
Import.insert(os.path.join(os.getcwd(), 'cad', 'flying_probe_5bar_final_assembly.step'), 'a')
PHI = math.radians(22.6606); PX, PY = 0.0, 115.0
groups = {
    'carriage': ['head_carriage_1_0'],
    'stepper': ['28BYJ-48_stepper_1_0', '28BYJ-48_stepper_1_1', '28BYJ-48_stepper_1_2', 'z_pinion_12T_m1_1_0'],
    'slider': ['z_slider_1_0'],
    'holder': ['probe_holder_1_0', 'probe_pin_30mm_1_0', 'probe_pin_30mm_1_1', 'spring_5x10_1_0'],
}
def hull(pts):
    pts = sorted(set(pts))
    if len(pts) < 3: return pts
    cross = lambda o, a, b: (a[0]-o[0])*(b[1]-o[1]) - (a[1]-o[1])*(b[0]-o[0])
    lo, up = [], []
    for p in pts:
        while len(lo) >= 2 and cross(lo[-2], lo[-1], p) <= 0: lo.pop()
        lo.append(p)
    for p in reversed(pts):
        while len(up) >= 2 and cross(up[-2], up[-1], p) <= 0: up.pop()
        up.append(p)
    return lo[:-1] + up[:-1]
def simplify(h, maxn):
    # Drop the vertex whose removal loses the least area, until maxn are left;
    # report how far the dropped corners stick out (covered by the clearance margin).
    h = list(h); worst = 0.0
    def area(a, b, c): return abs((b[0]-a[0])*(c[1]-a[1]) - (b[1]-a[1])*(c[0]-a[0])) / 2
    while len(h) > maxn:
        n = len(h)
        k = min(range(n), key=lambda i: area(h[i-1], h[i], h[(i+1) % n]))
        a, b, c = h[k-1], h[k], h[(k+1) % n]
        base = math.hypot(c[0]-a[0], c[1]-a[1]) or 1
        worst = max(worst, 2 * area(a, b, c) / base)
        h.pop(k)
    return h, worst
by = {o.Label: o for o in doc.Objects if o.TypeId == 'Part::Feature'}
out = {}
for g, labels in groups.items():
    pts = []
    for lab in labels:
        o = by[lab]
        s = o.Shape.copy(); s.Placement = o.getGlobalPlacement()
        verts, _ = s.tessellate(0.2)
        for v in verts:
            dx, dy = v.x - PX, v.y - PY
            pts.append((round(dx*math.cos(PHI) + dy*math.sin(PHI), 3), round(-dx*math.sin(PHI) + dy*math.cos(PHI), 3)))
    h = hull(pts)
    hs, err = simplify(h, 16)
    out[g] = {'hull': [[round(x, 2), round(y, 2)] for x, y in hs], 'full_vertices': len(h), 'dropped_mm': round(err, 2)}
json.dump(out, open(os.path.join(os.getcwd(), 'cad', 'head_hulls.json'), 'w'), indent=1)
print(json.dumps(out))
