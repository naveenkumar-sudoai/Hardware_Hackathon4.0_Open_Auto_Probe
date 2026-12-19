"""
5-Bar Flying Probe Tester -- FINAL BUDGET BUILD: two arms, acrylic links on plain M3 pivots (no ball bearings), glued 3 mm MDF base
==============================================
Most structure is cut from two sheet thicknesses (T3 = 3 mm, T5 = 5 mm).
Reuses purchased-part models and helpers from flying_probe_5bar.py (same folder).

Run:  python3 flying_probe_5bar_laser.py   -> out_laser/ (DXF per part, nested sheets, STEP, STL of the few printed parts)

DXFs are drawn at NOMINAL size on layer CUT (red). Apply your machine's kerf offset
in the laser software; cut dxf/kerf_test_coupon_5mm.dxf first to pick the bearing fit.
"""
import math, os, sys, json
import cadquery as cq
import flying_probe_5bar as B
from flying_probe_5bar import (box, cyl, cyly, cylx, hexp, slot, U, rz, wp, ik, A1, A2, CX,
    BLACK, DGREY, ALU, STEEL, ORANGE, GOLD, GREEN, BLUE, SILVER, WHITE, RED, SBLUE, RUBBER, BRASS,
    D_PIVOT, L1, L2, HOME, WS_YC, SV_L, SV_W, SV_TAB_Z, SV_HOLE_X, SV_HOLE_Y, SV_HORN_TOP, HORN_PCD,
    FOOT_H, EXT, FRAME_W, BED_W, BED_D, PCB_W, PCB_D, PCB_T, PROBE_CLEAR, HEAD_DROP,
    BRG_OD, BRG_ID, PIN_U, PIN_W, PIN_R, SL_U0, SL_U1, SL_W0, ENC_W, ENC_Y0, ENC_Y1, JACK_HOLE)

# ----------------------------------------------------------------------------
# PARAMETERS (laser variant)
# ----------------------------------------------------------------------------
T3, T5    = 3.0, 3.0          # ONE sheet thickness everywhere (T5 kept only as the tower/bearing-plate thickness name)
BUMP      = 3.0               # laser-cut foot pads glued under the deck
SLOT_CLR  = 0.05              # per-side clearance on tab slots (before kerf)
SHEET     = (600.0, 400.0)    # bed size used for the nested layouts
DECK_HW   = 108.0             # deck half width
DECK_Y0   = -28.0
DECK_Y1   = 2*WS_YC + 28.0
PARK      = 35.0              # each probe parks this far from board centre, on its own side
HOME      = (0.0, WS_YC - PARK)
DECK_T    = T3
DECK_TOP  = BUMP + DECK_T
BED_T     = 0.0               # no separate bed: the fixture sits straight on the deck
FIX_T     = T3                # fixture = one plain plate (demo build: no clamps)
BED_W, BED_D = 124.0, 104.0   # fixture plate size
LEDGE_H   = T3
FIX_TOP   = DECK_TOP + BED_T + FIX_T
PCB_TOP   = FIX_TOP + LEDGE_H + PCB_T
ZA        = PCB_TOP + PROBE_CLEAR + HEAD_DROP     # underside of proximal links
PROX_T    = 2*T3              # proximal link = 2 plates
LINK_T    = 2*T3              # distal link = 2 glued plates
WASH      = 0.5               # M3 plain washer thickness
LAY1      = PROX_T + WASH     # right distal link, one washer above the proximal link
LAY2      = LAY1 + LINK_T + WASH
SERVO_Z   = ZA - SV_HORN_TOP
TOWER_H   = SERVO_Z + SV_TAB_Z - DECK_TOP
HW        = TOWER_H - T5      # tower wall height
WY        = 14.5              # tower side-wall inner face
HC        = 35.0              # enclosure inner height = M3 standoff length
SL_LEN    = 46.0
OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "out_final")
CLAMPGREY = (0.42,0.43,0.46)

PARTS, INST, LASER = {}, [], {}
def part(name, pieces, kind="printed"):
    if not isinstance(pieces, list): pieces = [pieces]
    PARTS[name] = dict(pieces=pieces, kind=kind)
def reuse(*names):
    for n in names: PARTS[n] = B.PARTS[n]
def place(pname, pos=(0,0,0), rot=0.0, body="base", ex=(0,0,0), exl=(0,0,0)):
    INST.append(dict(part=pname, pos=tuple(pos), rot=rot, body=body, ex=tuple(ex), exl=tuple(exl),
                     name=f"{pname}_{sum(1 for i in INST if i['part']==pname)+1}"))
def laser(name, flat, t, color, orient=None, vis=None, dxf=None, engrave=None, mat=None):
    """flat = plate lying in XY, z in [0,t].  orient() puts it into the part frame for the 3D model."""
    o = orient or (lambda s: s)
    PARTS[name] = dict(pieces=[(o(vis if vis is not None else flat), color)], kind="laser", dxf=dxf or name)
    LASER.setdefault(dxf or name, dict(flat=flat, t=t, engrave=engrave or [], mat=mat or "3mm_MDF"))
def upXZ(s): return s.rotate((0,0,0),(1,0,0),90)                                   # flat x->X, y->Z, thickness -> -Y
def upYZ(s): return s.rotate((0,0,0),(1,0,0),90).rotate((0,0,0),(0,0,1),90)        # flat x->Y, y->Z, thickness -> +X
def pl(x0,x1,y0,y1,t): return box(x0,x1,y0,y1,0,t)
def cutr(s,x0,x1,y0,y1): return s.cut(box(min(x0,x1),max(x0,x1),min(y0,y1),max(y0,y1),-1,20))
def hole(s,x,y,r): return s.cut(cyl(x,y,-1,20,r))

DECK_HOLES, DECK_SLOTS = [], []

# ----------------------------------------------------------------------------
# FEET (laser-cut pads glued under the deck; there is no frame)
# ----------------------------------------------------------------------------
laser("foot_pad", cyl(0,0,0,T3,10), T3, BLACK)
for sx in (-1,1):
    for y in (DECK_Y0+12, WS_YC, DECK_Y1-12): place("foot_pad", (sx*95.0, y, 0))

# ----------------------------------------------------------------------------
# SERVO TOWERS (tab-and-slot, captive M3 nuts) + MG995
# ----------------------------------------------------------------------------
_i0, _h0, _s0 = len(INST), len(DECK_HOLES), len(DECK_SLOTS)      # everything from here to the end of PROBE HEAD is arm A
def tower_side():
    s = pl(CX-40,CX+40,0,HW,T5)
    for sx in (-1,1):
        s = s.union(pl(CX+sx*22-6,CX+sx*22+6,HW,HW+T5,T5)).union(pl(CX+sx*22-6,CX+sx*22+6,-DECK_T,0,T5))
    for sx in (-1,1):
        s = cutr(s,CX+sx*30-sx*SLOT_CLR,CX+sx*(30+T5)+sx*SLOT_CLR,22,42)                         # end-wall tab slot
    s = cutr(s,CX-9,CX+9,-0.01,12).cut(cyl(CX,12,-1,20,9))                                  # cable arch
    return s
def tower_top():
    s = pl(CX-40,CX+40,-WY-T5-5.5,WY+T5+5.5,T5).edges("|Z").fillet(3)
    s = cutr(s,CX-SV_L/2-0.4,CX+SV_L/2+0.4,-SV_W/2-0.3,SV_W/2+0.3)
    for sx in (-1,1):
        for sy in (-1,1):
            s = hole(s,CX+sx*SV_HOLE_X/2,sy*SV_HOLE_Y/2,1.25)      # pilot for the servo's own self-tapping screws
            s = cutr(s,CX+sx*22-6-SLOT_CLR,CX+sx*22+6+SLOT_CLR,sy*(WY-SLOT_CLR),sy*(WY+T5+SLOT_CLR))
    return s
def tower_end():
    s = U(pl(-WY,WY,0,HW,T5), pl(-WY-T5,-WY,22,42,T5), pl(WY,WY+T5,22,42,T5))
    return s
laser("tower_side_wall_a", tower_side(), T5, BLACK, lambda s: upXZ(s).translate((0,WY+T5,0)), dxf="tower_side_wall")
laser("tower_side_wall_b", tower_side(), T5, BLACK, lambda s: upXZ(s).translate((0,-WY,0)), dxf="tower_side_wall")
laser("tower_top_plate", tower_top(), T5, BLACK, lambda s: s.translate((0,0,HW)))
laser("tower_end_wall_a", tower_end(), T5, BLACK, lambda s: upYZ(s).translate((CX+30,0,0)), dxf="tower_end_wall")
laser("tower_end_wall_b", tower_end(), T5, BLACK, lambda s: upYZ(s).translate((CX-30-T5,0,0)), dxf="tower_end_wall")
reuse("MG995_servo", "servo_horn_25T")

t1h, t2h, B1h, B2h = ik(*HOME)
for sx, rot, th, body in ((-1,180,t1h,"p1"),(1,0,t2h,"p2")):
    ax = sx*D_PIVOT/2; f = 1 if rot==0 else -1
    for n in ("tower_side_wall_a","tower_side_wall_b","tower_top_plate","tower_end_wall_a","tower_end_wall_b"):
        place(n, (ax,0,DECK_TOP), rot)
    place("MG995_servo", (ax,0,SERVO_Z), rot)
    place("servo_horn_25T", (ax,0,SERVO_Z), math.degrees(th), body)
    for tx in (-1,1):
        for ty in (-1,1):
            xs = sorted((ax+f*(CX+tx*22-6-SLOT_CLR), ax+f*(CX+tx*22+6+SLOT_CLR)))
            ys = sorted((f*ty*(WY-SLOT_CLR), f*ty*(WY+T5+SLOT_CLR)))
            DECK_SLOTS.append((xs[0],xs[1],ys[0],ys[1]))

# ----------------------------------------------------------------------------
# LINKS (stacked plates)
# ----------------------------------------------------------------------------
ACR = "3mm_acrylic"
def proximal_plate():
    s = B.outline(L1, 13, 8, T3)
    s = hole(s,0,0,3.5)
    for k in range(4):                      # placeholder pattern: match these to the plastic horn in your servo packet
        a = math.radians(45+90*k); s = hole(s,HORN_PCD/2*math.cos(a),HORN_PCD/2*math.sin(a),1.1)
    return hole(s,L1,0,1.6)
def distal_plate(left):
    s = cq.Workplane("XY").center(L2/2,0).slot2D(L2+14,14).extrude(T3)
    s = hole(hole(s,0,0,1.6),L2,0,1.6)
    if left:
        for u in (28,36): s = hole(s,L2-u,0,1.6)     # locating holes for the two pegs on the probe head
    return s
laser("proximal_plate", proximal_plate(), T3, DGREY, mat=ACR)
laser("distal_plate_R", distal_plate(False), T3, DGREY, mat=ACR)
laser("distal_plate_L", distal_plate(True), T3, DGREY, mat=ACR)
laser("spacer_disc", cyl(0,0,0,T3,6).cut(cyl(0,0,-1,9,1.6)), T3, DGREY, mat=ACR)
part("M3x25_screw_head_down", (U(cyl(0,0,-2.2,0,2.9), cyl(0,0,0,25,1.5)), STEEL), "bought")
part("M3_nut", (hexp(0,0,0,2.4,5.5).cut(cyl(0,0,-1,3,1.5)), STEEL), "bought")
part("M3_washer", (cyl(0,0,0,WASH,3.5).cut(cyl(0,0,-1,1,1.6)), STEEL), "bought")

E = HOME
psi1 = math.degrees(math.atan2(E[1]-B1h[1], E[0]-B1h[0])); psi2 = math.degrees(math.atan2(E[1]-B2h[1], E[0]-B2h[0]))
HEAD_ROT = psi1 + 180.0
for A, th, body in ((A1,t1h,"p1"),(A2,t2h,"p2")):
    for k in (0,1): place("proximal_plate", (A[0],A[1],ZA+k*T3), math.degrees(th), body)
# left elbow B1: two spacer discs lift the left distal link one layer
place("M3x25_screw_head_down", (*B1h,ZA), 0, "p1")
for k in (0,1): place("spacer_disc", (*B1h,ZA+PROX_T+k*T3), 0, "p1")
for k in (0,1): place("M3_washer", (*B1h,ZA+PROX_T+2*T3+k*WASH), 0, "p1")
for k in (0,1): place("distal_plate_L", (*B1h,ZA+LAY2+k*T3), psi1, "d1")
place("M3_washer", (*B1h,ZA+LAY2+LINK_T), 0, "p1"); place("M3_nut", (*B1h,ZA+LAY2+LINK_T+WASH), 0, "p1")
# right elbow B2
place("M3_washer", (*B2h,ZA-WASH), 0, "p2"); place("M3x25_screw_head_down", (*B2h,ZA-WASH), 0, "p2")
place("M3_washer", (*B2h,ZA+PROX_T), 0, "p2")
for k in (0,1): place("distal_plate_R", (*B2h,ZA+LAY1+k*T3), psi2, "d2")
place("M3_washer", (*B2h,ZA+LAY1+LINK_T), 0, "p2"); place("M3_nut", (*B2h,ZA+LAY1+LINK_T+WASH), 0, "p2")
# probe joint E: screw head sits in a counterbore under the carriage ear
place("M3x25_screw_head_down", (*E,ZA), 0, "d1")
place("M3_washer", (*E,ZA+PROX_T), 0, "d1"); place("M3_washer", (*E,ZA+LAY1+LINK_T), 0, "d1")
place("M3_washer", (*E,ZA+LAY2+LINK_T), 0, "d1"); place("M3_nut", (*E,ZA+LAY2+LINK_T+WASH), 0, "d1")

# ----------------------------------------------------------------------------
# PROBE HEAD (the few parts that stay 3D printed)
# ----------------------------------------------------------------------------
def carriage():
    s = U(box(0,42,-11,11,-4,PROX_T), cyl(0,0,-4,PROX_T,11), box(24,40,-7,7,PROX_T,LAY2),
          box(9.3,26,-9,9,-28,-4), box(9.3,53,-9,-6,-38,-4),
          cyl(28,0,LAY2,LAY2+4,1.5), cyl(36,0,LAY2,LAY2+4,1.5))          # two pegs locate it in the left distal link
    s = s.cut(cyl(0,0,-5,PROX_T+1,1.6)).cut(cyl(0,0,-5,0,3.1))            # pivot hole + counterbore for the screw head
    s = s.cut(box(SL_U0-0.15,SL_U1+0.15,-5.15,5.15,-29,PROX_T+1))
    s = s.cut(box(SL_U1,26.1,-3.4,3.4,-29,-3.9))
    s = s.cut(cyly(PIN_U,PIN_W,-9.1,-5.9,4.8))
    s = s.cut(cyly(PIN_U-17.5,PIN_W+8,-9.1,-1,1.25)).cut(cyly(PIN_U+17.5,PIN_W+8,-9.1,-5.9,1.25))
    return s.cut(box(PIN_U-8.5,PIN_U+8.5,-11.1,-9,-4.1,-1.0))
part("head_carriage", (carriage(), BLACK))
B.SL_LEN = SL_LEN
part("z_slider", (B.slider(), DGREY))
# Probe holder with a TILTED spring pin. The pin leans 15 degrees so its tip lands ahead of the head, off the joint axis,
# which lets the two probes reach pads a few millimetres apart. Firmware must add this tool offset (TIP_U, TIP_V).
TIP_U, TIP_V, TILT = -9.0, -11.5, 15.0          # tip position in the head frame (mm), pin tilt from vertical (deg)
_sn, _cs = math.sin(math.radians(TILT)), math.cos(math.radians(TILT))
_ax = cq.Vector(0, _sn, _cs)                    # pin axis, pointing up; the pin leans in the -v direction going down
_tip = cq.Vector(TIP_U, TIP_V, -12.0)
def _along(t0, t1, r): return wp(cq.Solid.makeCylinder(r, t1-t0, _tip + _ax*t0, _ax))
def _vs(s): return TIP_V + (s+12.0)*_sn/_cs     # v of the pin axis at height s
nose = (cq.Workplane("YZ").polyline([(_vs(-4)-2,-4),(_vs(-4)+2,-4),(_vs(2)+4.3,2),(_vs(16)+4.3,16),(_vs(16)-4.3,16),(_vs(2)-4.3,2)]).close()
        .extrude(8.1).translate((-13.0,0,0)))
holder = U(box(-4.5,6.9,-5,5,-4,16), nose, box(-4.95,-4.5,-5,0,-4,16))
holder = holder.cut(_along(4,32,0.65))
for k in range(0,5): holder = holder.cut(_along(14.5,25.9,2.9).translate((-k,0,0)))     # spring chamber, open to the -u face
part("probe_holder", (holder, ORANGE))
part("probe_pin_30mm", [(U(_along(0.9,30,0.4), _along(30,31,1.2), wp(cq.Solid.makeCone(0.03,0.4,0.9,_tip,_ax))), SILVER),
                        (_along(14.6,16.4,1.3), (0.85,0.82,0.7))], "bought")      # epoxy bead on the pin, inside the chamber under the spring
part("spring_5x10", (_along(16.5,25.8,2.5).cut(_along(16,26,2.0)), STEEL), "bought")
part("M3x6_height_screw", (U(cyl(5,0,17,23,1.5), cyl(5,0,23,25.2,2.9)), STEEL), "bought")
part("M3x6_lock_screw", (U(cyly(1,8,5.0,11,1.5), cyly(1,8,11,13.2,2.9)), STEEL), "bought")
part("M3x6_screw", (U(cyly(0,0,-2.2,0,2.9), cyly(0,0,0,6,1.5)), STEEL), "bought")
reuse("z_pinion_12T_m1", "28BYJ-48_stepper")
hp = (E[0],E[1],ZA); c_, s_ = math.cos(math.radians(HEAD_ROT)), math.sin(math.radians(HEAD_ROT))
place("head_carriage", hp, HEAD_ROT, "d1")
place("28BYJ-48_stepper", hp, HEAD_ROT, "d1", exl=(0,-45,0))
place("z_pinion_12T_m1", hp, HEAD_ROT, "pin", exl=(0,30,0))
for su in (-1,1):
    hx = PIN_U+su*17.5
    place("M3x6_screw", (E[0]+hx*c_+9.8*s_, E[1]+hx*s_-9.8*c_, ZA+PIN_W+8), HEAD_ROT, "d1", exl=(0,-70,0))
zp = (E[0],E[1],ZA+SL_W0)
place("z_slider", zp, HEAD_ROT, "z"); place("probe_holder", zp, HEAD_ROT, "z", exl=(-35,0,0))
place("probe_pin_30mm", zp, HEAD_ROT, "z", exl=(-35,0,0)); place("spring_5x10", zp, HEAD_ROT, "z", exl=(-35,0,0))
place("M3x6_height_screw", zp, HEAD_ROT, "z"); place("M3x6_lock_screw", zp, HEAD_ROT, "z", exl=(0,30,0))

# ----------------------------------------------------------------------------
# ARM B = arm A rotated 180 deg about the board centre (identical parts, no mirrored pieces)
# ----------------------------------------------------------------------------
for i in list(INST[_i0:]):
    x,y,z = i["pos"]
    j = dict(i, pos=(-x, 2*WS_YC-y, z), rot=i["rot"]+180.0, body=i["body"] if i["body"]=="base" else i["body"]+"b")
    j["name"] = f"{i['part']}_{sum(1 for q in INST if q['part']==i['part'])+1}"
    INST.append(j)
for x,y,d in list(DECK_HOLES[_h0:]): DECK_HOLES.append((-x, 2*WS_YC-y, d))
for x0,x1,y0,y1 in list(DECK_SLOTS[_s0:]): DECK_SLOTS.append((-x1,-x0,2*WS_YC-y1,2*WS_YC-y0))

# ----------------------------------------------------------------------------
# PCB PLATFORM (all flat plates)
# ----------------------------------------------------------------------------
BC = (0.0, WS_YC)
DOWELS = ((-75,-40),(75,40)); FIXSCR = ((-75,40),(75,-40)); FENCE_SCR = ((-53,-43),(5,-43),(-53,-5))
CORN = [(sx*(BED_W/2-8), sy*(BED_D/2-8)) for sx in (-1,1) for sy in (-1,1)]
def rrect(t): return pl(-BED_W/2,BED_W/2,-BED_D/2,BED_D/2,t).edges("|Z").fillet(6)
def xslots(s, w):
    for sy in (-22,22): s = s.cut(slot(32,80,w,-1,20).translate((0,sy,0)))
    for sx in (-22,22): s = s.cut(rz(slot(8,62,w,-1,20),90).translate((sx,0,0)))
    return s
def fixture(lower):
    s = xslots(rrect(T3), 6.2 if lower else 3.4)
    return s
GRID = [(x,-BED_D/2+4,x,BED_D/2-4) for x in range(-80,81,10)] + [(-BED_W/2+4,y,BED_W/2-4,y) for y in range(-60,61,10)]
fu = fixture(False); fuv = fu
for x0,y0,x1,y1 in GRID: fuv = fuv.cut(box(min(x0,x1)-0.3,max(x0,x1)+0.3,min(y0,y1)-0.3,max(y0,y1)+0.3,T3-0.4,T3+1))
laser("fixture_plate", rrect(T3), T3, DGREY)
px, py = PCB_W/2, PCB_D/2
def fence(ledge):
    e = 2.0 if ledge else 0.0
    s = U(pl(-px-6,10,-py-6,-py+e,T3), pl(-px-6,-px+e,-py-6,0,T3))
    return s
laser("fence_ledge", fence(True), T3, CLAMPGREY); laser("fence_wall", fence(False), T3, CLAMPGREY)
reuse("DUT_demo_PCB_100x80")
zb = DECK_TOP
place("fixture_plate", (*BC,zb))
place("fence_ledge", (*BC,FIX_TOP)); place("fence_wall", (*BC,FIX_TOP+T3))
place("DUT_demo_PCB_100x80", (*BC,FIX_TOP+LEDGE_H))

# ----------------------------------------------------------------------------
# ELECTRONICS (open on the deck, held by cable ties through deck slots; nothing is screwed)
# ----------------------------------------------------------------------------
P_GLY = (-75.0, 52.0); P_ULNS = ((-22.0, 52.0), (-80.0, 248.0)); P_BUCKS = ((30.0, 42.0), (30.0, 66.0))
P_CAPS = ((62.0, 42.0), (62.0, 66.0)); P_JACK = (95.0, 52.0, 17.0)
reuse("GLYPH_C3_ESP32-C3_board", "ULN2003_driver_board")
def tie(x, y, hw, offs=(0.0,)):        # pair of 5 x 2 mm deck slots either side of a part, for one cable tie each
    for o in offs:
        for sy in (-1,1): DECK_SLOTS.append((x+o-2.5, x+o+2.5, y+sy*(hw+2)-1, y+sy*(hw+2)+1))
gx, gy = P_GLY
def cradle():
    s = pl(-19,19,-25.9,27.9,T3).edges("|Z").fillet(2)
    s = cutr(s,-11.55,11.55,-30,25.55)
    return cutr(cutr(s,-19.1,-16.6,-2.5,2.5),16.6,19.1,-2.5,2.5)
laser("glyph_cradle_frame", cradle(), T3, BLACK)
place("glyph_cradle_frame", (gx,gy,DECK_TOP), 270)            # USB-C faces the left deck edge
place("GLYPH_C3_ESP32-C3_board", (gx,gy,DECK_TOP), 270)
for sy in (-1,1): DECK_SLOTS.append((gx-2.5, gx+2.5, gy+sy*17.85-1.25, gy+sy*17.85+1.25))
for P in P_ULNS: place("ULN2003_driver_board", (P[0],P[1],DECK_TOP)); tie(P[0],P[1],16.0,(-9.0,9.0))
def mp1584():      # Mini MP1584EN module, 22 x 17 x 4 mm
    b = box(-11,11,-8.5,8.5,0,1.6)
    return [(b,GREEN),(box(-3.5,3.5,-3.5,3.5,1.6,4.6).translate((3.5,-2,0)),(0.2,0.2,0.21)),
            (box(-2.5,2.5,-2,2,1.6,3.1).translate((-5,-3,0)),(0.06,0.06,0.06)),(box(-1.7,1.7,-1.7,1.7,1.6,3.6).translate((-5,4,0)),SBLUE)]
part("MP1584_buck_module", mp1584(), "bought")
for P in P_BUCKS: place("MP1584_buck_module", (P[0],P[1],DECK_TOP)); tie(P[0],P[1],8.5)
def capacitor():
    z = 5.0
    can = cyly(0,z,-8.5,8.5,5.0); stripe = cyly(0,z,-6,6,5.05).cut(box(-9,9,-9,9,z-9,z+3.6))
    legs = U(cyly(-2.5,z,-13.5,-8.5,0.3), cyly(2.5,z,-13.5,-8.5,0.3))
    return [(can,(0.08,0.08,0.10)),(stripe,(0.75,0.75,0.75)),(cyly(0,z,8.5,8.7,4.4),SILVER),(legs,SILVER)]
part("capacitor_220uF_50V", capacitor(), "bought")
for P in P_CAPS:
    place("capacitor_220uF_50V", (P[0],P[1],DECK_TOP), 90)
    for sy in (-1,1): DECK_SLOTS.append((P[0]-2.5,P[0]+2.5,P[1]+sy*7-1,P[1]+sy*7+1))
def jack_bracket():      # flat x = machine Y, flat y = height; glued into two deck slots
    jy = P_JACK[1]
    s = pl(jy-15,jy+15,0,30,T3)
    for dy in (-9,9): s = s.union(pl(jy+dy-4,jy+dy+4,-DECK_T,0,T3))
    return hole(s,jy,P_JACK[2],JACK_HOLE/2+0.1)
laser("jack_bracket", jack_bracket(), T3, BLACK, lambda s: upYZ(s).translate((P_JACK[0],0,0)))
place("jack_bracket", (0,0,DECK_TOP))
for dy in (-9,9): DECK_SLOTS.append((P_JACK[0]-SLOT_CLR,P_JACK[0]+T3+SLOT_CLR,P_JACK[1]+dy-4-SLOT_CLR,P_JACK[1]+dy+4+SLOT_CLR))
B.ENC_WALL = T3
part("DC_jack_panel_mount_5.5x2.1", B.jack(), "bought")
place("DC_jack_panel_mount_5.5x2.1", (P_JACK[0]+T3,P_JACK[1],DECK_TOP+P_JACK[2]), 90)

# ----------------------------------------------------------------------------
# DECK
# ----------------------------------------------------------------------------
deck = pl(-DECK_HW,DECK_HW,DECK_Y0,DECK_Y1,DECK_T).edges("|Z").fillet(8)
for x,y,dia in DECK_HOLES: deck = hole(deck,x,y,dia/2)
for x0,x1,y0,y1 in DECK_SLOTS: deck = cutr(deck,x0,x1,y0,y1)
laser("deck_plate", deck, DECK_T, DGREY)
place("deck_plate", (0,0,BUMP))

# ----------------------------------------------------------------------------
# exploded-view offsets
# ----------------------------------------------------------------------------
_EX = {"foot_pad":-25,"jack_bracket":0,"clamp_knob":70,"M3x25_screw_head_up":100,"MP1584":30,"probe_pin":20,"spring_5x10":40,"M3x6_height":84,"M3x6_lock":58,"M3x6_screw":95,"deck_plate":-22,"tower_top_plate":28,"tower_":0,"MG995":70,"servo_horn":105,
       "pcb_bed":10,"dowel":20,"fixture_plate":24,"fence_ledge":52,"fence_wall":62,"clamp_base":52,"clamp_top":62,
       "DUT":78,"thumbscrew":96,"enclosure_lid":70,"enclosure_":0,"standoff_M3x35":22,"standoff_M3x6":12,"GLYPH":48,"ULN":40,"LM2596":40,
       "capacitor":30,"glyph_cradle_base":10,"glyph_cradle_frame":22,"glyph_retainer":34,"DC_jack":0,
       "head_carriage":95,"28BYJ":95,"z_pinion":95,"M3x8":95,"z_slider":58,"probe_holder":58,"pogo":30,"adjust_screw":84,"lock_thumb":58}
for i in INST:
    p = i["part"]; k = next((k for k in _EX if p.startswith(k)), None)
    if p.startswith("DC_jack"): i["ex"] = (0,-45,0)
    elif p=="M3_nut" and i["body"]=="base": i["ex"] = (0,0,18)
    elif k is not None: i["ex"] = (0,0,_EX[k])
    else:
        z = i["pos"][2]-ZA                       # arm stack: spread proportionally to height
        i["ex"] = (0,0,150+3.2*z) if p!="M5_nyloc_nut" or z>0 else (0,0,72)

# ----------------------------------------------------------------------------
# OUTPUT
# ----------------------------------------------------------------------------
def loc(i, k=0.0):
    x,y,z = i["pos"]; ex = i["ex"]; exl = i["exl"]; a = math.radians(i["rot"])
    lx = exl[0]*math.cos(a)-exl[1]*math.sin(a); ly = exl[0]*math.sin(a)+exl[1]*math.cos(a)
    return cq.Location(cq.Vector(x+k*(ex[0]+lx), y+k*(ex[1]+ly), z+k*(ex[2]+exl[2])), cq.Vector(0,0,1), i["rot"])
def assembly(k=0.0):
    a = cq.Assembly(name="flying_probe_5bar_laser")
    for i in INST:
        sub = cq.Assembly(name=i["name"])
        for n,(sh,col) in enumerate(PARTS[i["part"]]["pieces"]): sub.add(sh, name=f"{i['name']}_{n}", color=cq.Color(*col))
        a.add(sub, name=i["name"], loc=loc(i,k))
    return a
def world_shape(i):
    return cq.Compound.makeCompound([sh.val() for sh,_ in PARTS[i["part"]]["pieces"]]).located(loc(i))
def qty(dxfname): return sum(1 for i in INST if PARTS[i["part"]].get("dxf")==dxfname)

def new_doc():
    from cadquery.occ_impl.exporters.dxf import DxfDocument
    d = DxfDocument(); d.add_layer("CUT", color=1); d.add_layer("ENGRAVE", color=5); d.add_layer("LABEL", color=3); d.add_layer("SHEET", color=8)
    return d
def add_part(d, L, dx=0.0, dy=0.0, rot=0.0):
    f = L["flat"].faces("<Z").rotate((0,0,0),(0,0,1),rot).translate((dx,dy,0))
    d.add_shape(f, "CUT")
    a = math.radians(rot); c,s = math.cos(a), math.sin(a)
    for x0,y0,x1,y1 in L["engrave"]:
        d.msp.add_line((dx+x0*c-y0*s, dy+x0*s+y0*c), (dx+x1*c-y1*s, dy+x1*s+y1*c), dxfattribs={"layer":"ENGRAVE"})

def export_dxf():
    os.makedirs(OUT+"/dxf", exist_ok=True)
    rows = []
    for n,L in LASER.items():
        q = L.get("q") or qty(n); L["q"] = q
        d = new_doc(); add_part(d, L); d.document.saveas(f"{OUT}/dxf/{n}__{L['mat']}__x{q}.dxf")
        bb = L["flat"].val().BoundingBox(); f0 = L["flat"].faces("<Z").val()
        rows.append((L["mat"], n, q, round(bb.xlen,1), round(bb.ylen,1), round(f0.Area()*q/100,1), round(sum(e.Length() for e in f0.Edges())*q/1000,2)))
    # nested layouts, one DXF per material, shelf packing onto SHEET-sized beds
    GAP = 5.0; summary = {}
    for mat in sorted(set(L["mat"] for L in LASER.values())):
        items = []
        for n,L in LASER.items():
            if L["mat"]!=mat: continue
            bb = L["flat"].val().BoundingBox(); r = 90.0 if bb.ylen>bb.xlen and bb.ylen<=SHEET[0]-2*GAP else 0.0
            w,h = (bb.ylen,bb.xlen) if r else (bb.xlen,bb.ylen)
            for _ in range(L["q"]): items.append((h,w,n,L,r,bb))
        items.sort(key=lambda t:(-t[0],-t[1]))
        d = new_doc(); sheet = 0; x = GAP; y = GAP; rowh = 0.0
        def frame(k): d.msp.add_lwpolyline([(k*(SHEET[0]+30),0),(k*(SHEET[0]+30)+SHEET[0],0),(k*(SHEET[0]+30)+SHEET[0],SHEET[1]),(k*(SHEET[0]+30),SHEET[1])], close=True, dxfattribs={"layer":"SHEET"})
        frame(0)
        for h,w,n,L,r,bb in items:
            if x+w+GAP > SHEET[0]: x = GAP; y += rowh+GAP; rowh = 0.0
            if y+h+GAP > SHEET[1]: sheet += 1; frame(sheet); x = GAP; y = GAP; rowh = 0.0
            ox = sheet*(SHEET[0]+30)+x;
            if r: dx,dy = ox+bb.ymax, y-bb.xmin     # after +90 deg rotation: x' = -y, y' = x
            else: dx,dy = ox-bb.xmin, y-bb.ymin
            add_part(d, L, dx, dy, r)
            x += w+GAP; rowh = max(rowh,h)
        d.document.saveas(f"{OUT}/sheet_layout__{mat}.dxf"); summary[mat] = sheet+1
    with open(OUT+"/cut_list.csv","w") as f:
        f.write("material,part,qty,width_mm,height_mm,total_area_cm2,total_cut_length_m\n")
        for r in sorted(rows): f.write(",".join(map(str,r))+"\n")
    summary["area_cm2"] = round(sum(r[5] for r in rows)); summary["cut_m"] = round(sum(r[6] for r in rows),1); summary["pieces"] = sum(r[2] for r in rows)
    return summary

if __name__ == "__main__":
    os.makedirs(OUT, exist_ok=True)
    what = sys.argv[1:] or ["mesh","dxf","step","parts"]
    print(f"ZA={ZA:.1f} tower_h={TOWER_H:.1f} HW={HW:.1f} deck_top={DECK_TOP:.1f} pcb_top={PCB_TOP:.1f}")
    if "mesh" in what:
        meshes = {}
        for n,p in PARTS.items():
            if not any(i["part"]==n for i in INST): continue
            ps = []
            for sh,col in p["pieces"]:
                v,t = sh.val().tessellate(0.04, 0.25)
                ps.append(dict(c=col, v=[round(c,3) for q in v for c in (q.x,q.y,q.z)], t=[c for q in t for c in q]))
            meshes[n] = dict(kind=p["kind"], pieces=ps)
        inst = [dict(part=i["part"], name=i["name"], pos=i["pos"], rot=i["rot"], body=i["body"], ex=i["ex"], exl=i["exl"]) for i in INST]
        kin = dict(off=[TIP_U,TIP_V],tilt=TILT,park=PARK,d=D_PIVOT,L1=L1,L2=L2,home=HOME,ws=[B.WS_W,B.WS_H,WS_YC],za=ZA,travel=B.Z_TRAVEL,clear=PROBE_CLEAR,pin=[PIN_U,PIN_W,PIN_R],pcb_top=PCB_TOP,deck_top=DECK_TOP)
        json.dump(dict(meshes=meshes, inst=inst, kin=kin), open(OUT+"/meshes.json","w")); print("mesh ok", len(INST), "instances")
    if "dxf" in what: print("dxf ok, sheets per material:", export_dxf())
    if "step" in what:
        assembly(0).save(OUT+"/flying_probe_5bar_final_assembly.step"); print("step ok")
    if "parts" in what:
        os.makedirs(OUT+"/printed_parts", exist_ok=True)
        for n,p in PARTS.items():
            if p["kind"]!="printed" or not any(i["part"]==n for i in INST): continue
            c = wp(cq.Compound.makeCompound([sh.val() for sh,_ in p["pieces"]]))
            cq.exporters.export(c, f"{OUT}/printed_parts/{n}.step"); cq.exporters.export(c, f"{OUT}/printed_parts/{n}.stl", tolerance=0.02, angularTolerance=0.2)
        print("printed:", [n for n,p in PARTS.items() if p["kind"]=="printed"])
