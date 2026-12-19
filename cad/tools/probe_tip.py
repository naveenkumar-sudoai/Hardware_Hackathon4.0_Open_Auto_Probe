import FreeCAD, Import, os
doc = FreeCAD.newDocument('a')
Import.insert(os.path.join(os.getcwd(),'cad','flying_probe_5bar_final_assembly.step'), 'a')
for o in doc.Objects:
    if o.TypeId!='Part::Feature' or not o.Shape.Solids: continue
    if not any(k in o.Label for k in ('probe_pin','z_slider','z_pinion','probe_holder','spring')): continue
    s=o.Shape.copy(); s.Placement=o.getGlobalPlacement()
    vs=sorted(s.Vertexes,key=lambda v:v.Point.z)
    lo=vs[0].Point; hi=vs[-1].Point
    print(o.Label,'low',[round(x,2) for x in lo],'high',[round(x,2) for x in hi],'nverts',len(vs),'bb',[round(x,2) for x in (s.BoundBox.XMin,s.BoundBox.YMin,s.BoundBox.ZMin,s.BoundBox.XMax,s.BoundBox.YMax,s.BoundBox.ZMax)])
