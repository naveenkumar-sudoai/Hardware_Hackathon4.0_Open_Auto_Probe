# Run from the project folder: freecad.cmd tools/dump_step.py
# Writes cad/parts.json: every solid part's global placement, bounding box and small cylinder axes.
import FreeCAD, Import, Part, os, json
path = os.path.join(os.getcwd(), 'cad', 'flying_probe_5bar_final_assembly.step')
doc = FreeCAD.newDocument('a')
Import.insert(path, 'a')
out = []
for o in doc.Objects:
    if o.TypeId != 'Part::Feature' or o.Shape.isNull() or not o.Shape.Solids:
        continue
    gp = o.getGlobalPlacement()
    s = o.Shape.copy(); s.Placement = gp
    bb = s.BoundBox
    holes = set()
    for f in s.Faces:
        if isinstance(f.Surface, Part.Cylinder) and f.Surface.Radius < 4:
            c = f.Surface.Center
            holes.add((round(c.x,1), round(c.y,1), round(f.Surface.Radius,2)))
    out.append({'label': o.Label,
                'pos': [round(v,2) for v in gp.Base],
                'rot': [round(v,4) for v in gp.Rotation.toEuler()],
                'bb': [round(v,2) for v in (bb.XMin,bb.YMin,bb.ZMin,bb.XMax,bb.YMax,bb.ZMax)],
                'holes': sorted(holes)[:20]})
open(os.path.join(os.getcwd(), 'cad', 'parts.json'), 'w').write(json.dumps(out, indent=1))
print('parts', len(out))
