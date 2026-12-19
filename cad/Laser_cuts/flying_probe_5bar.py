"""
5-Bar Parallel Robot Flying Probe Tester -- parametric CadQuery model
=====================================================================
Units: mm.  X = left/right, Y = rear(-)/front(+), Z = up, Z=0 at table.
Origin: midway between the two servo axes.

Run:  python3 flying_probe_5bar.py            -> out/ (STEP, STL, meshes.json)
All critical dimensions are in the PARAMETERS block below.
"""
import math, json, os, sys
import cadquery as cq

# ----------------------------------------------------------------------------
# PARAMETERS
# ----------------------------------------------------------------------------
# --- 5-bar kinematics
D_PIVOT   = 100.0     # distance between servo axes A1-A2
L1        = 100.0     # proximal (servo-driven) link, A-B
L2        = 140.0     # distal link, B-E
WS_W, WS_H = 100.0, 80.0   # probe working area (X, Y)
WS_YC     = 150.0     # working-area centre, distance in front of servo axes
HOME      = (0.0, WS_YC)   # pose used for the assembly

# --- frame
FRAME_W   = 320.0
FRAME_Y0, FRAME_Y1 = -100.0, 240.0
FOOT_H    = 8.0
EXT       = 20.0      # 2020 extrusion
DECK_T    = 4.0
DECK_TOP  = FOOT_H + EXT + DECK_T

# --- PCB platform
BED_W, BED_D, BED_T = 170.0, 140.0, 6.0
FIX_T     = 6.0
LEDGE_H   = 3.0       # PCB sits this far above fixture (bottom-side parts)
PCB_W, PCB_D, PCB_T = 100.0, 80.0, 1.6
FIX_TOP   = DECK_TOP + BED_T + FIX_T
PCB_TOP   = FIX_TOP + LEDGE_H + PCB_T

# --- probe head
PROBE_CLEAR = 16.0    # retracted tip height above PCB
Z_TRAVEL    = 18.0    # stepper Z stroke (16 to touch + 2 spring over-travel)
HEAD_DROP   = 52.0    # link layer bottom -> retracted probe tip
RACK_MOD    = 1.0
PINION_T    = 12

# --- link layers (heights above ZA = underside of proximal links)
ZA        = PCB_TOP + PROBE_CLEAR + HEAD_DROP
PROX_T    = 8.0
WEB_T     = 6.0
BOSS_H    = 11.0      # two stacked 685ZZ (2 x 5) + 1 mm retaining lip
LAY1      = 9.0       # right distal layer
LAY2      = 21.0      # left distal layer
LINK_W    = 14.0

# --- 685ZZ bearing
BRG_OD, BRG_ID, BRG_W = 11.0, 5.0, 5.0
BRG_FIT   = 0.05      # diametral press allowance for FDM seat

# --- MG995 servo (nominal)
SV_L, SV_W, SV_H = 40.7, 19.7, 37.0
SV_TAB_Z, SV_TAB_T, SV_TAB_L = 27.5, 2.5, 54.4
SV_HOLE_X, SV_HOLE_Y = 49.5, 10.0
SV_SHAFT_OFF = 10.35  # shaft axis from body centre
SV_HORN_TOP  = 45.5   # servo bottom -> top face of horn disc
HORN_PCD     = 14.0
SERVO_Z   = ZA - SV_HORN_TOP
TOWER_H   = SERVO_Z + SV_TAB_Z - DECK_TOP

# --- electronics enclosure (rear)
ENC_W, ENC_Y0, ENC_Y1, ENC_H = 236.0, -92.0, -32.0, 36.0
ENC_WALL  = 2.4
JACK_HOLE = 8.0       # panel-mount DC jack thread (DC-099 style, M8)

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "out")

# colours
BLACK=(0.07,0.07,0.08); DGREY=(0.22,0.23,0.25); ALU=(0.80,0.81,0.83)
STEEL=(0.62,0.63,0.66); ORANGE=(1.0,0.42,0.0); GOLD=(0.88,0.70,0.25)
GREEN=(0.05,0.38,0.18); BLUE=(0.10,0.25,0.62); SILVER=(0.75,0.76,0.78)
WHITE=(0.9,0.9,0.88); RED=(0.8,0.1,0.1); SBLUE=(0.25,0.5,0.85); RUBBER=(0.03,0.03,0.03)
PCBBLK=(0.05,0.07,0.10); BRASS=(0.78,0.62,0.25)

# ----------------------------------------------------------------------------
# kinematics
# ----------------------------------------------------------------------------
A1 = (-D_PIVOT/2, 0.0); A2 = (D_PIVOT/2, 0.0)

def ik(x, y):
    """Inverse kinematics, elbows-out working mode. Returns t1,t2 (rad), B1, B2."""
    r1 = math.hypot(x-A1[0], y); r2 = math.hypot(x-A2[0], y)
    c1 = (L1*L1+r1*r1-L2*L2)/(2*L1*r1); c2 = (L1*L1+r2*r2-L2*L2)/(2*L1*r2)
    t1 = math.atan2(y, x-A1[0]) + math.acos(c1)
    t2 = math.atan2(y, x-A2[0]) - math.acos(c2)
    B1 = (A1[0]+L1*math.cos(t1), L1*math.sin(t1))
    B2 = (A2[0]+L1*math.cos(t2), L1*math.sin(t2))
    return t1, t2, B1, B2

# ----------------------------------------------------------------------------
# geometry helpers
# ----------------------------------------------------------------------------
def wp(s): return cq.Workplane("XY").newObject([s])
def box(x0,x1,y0,y1,z0,z1):
    return cq.Workplane("XY").box(x1-x0,y1-y0,z1-z0,centered=False).translate((x0,y0,z0))
def cyl(x,y,z0,z1,r):
    return cq.Workplane("XY").circle(r).extrude(z1-z0).translate((x,y,z0))
def cyly(x,z,y0,y1,r):
    return wp(cq.Solid.makeCylinder(r, y1-y0, cq.Vector(x,y0,z), cq.Vector(0,1,0)))
def cylx(y,z,x0,x1,r):
    return wp(cq.Solid.makeCylinder(r, x1-x0, cq.Vector(x0,y,z), cq.Vector(1,0,0)))
def hexp(x,y,z0,z1,af):
    return cq.Workplane("XY").polygon(6, af/math.cos(math.pi/6)).extrude(z1-z0).translate((x,y,z0))
def slot(x0,x1,w,z0,z1):
    return cq.Workplane("XY").center((x0+x1)/2,0).slot2D(x1-x0,w).extrude(z1-z0).translate((0,0,z0))
def U(*s):
    r = s[0]
    for o in s[1:]: r = r.union(o)
    return r
def rz(s, a): return s.rotate((0,0,0),(0,0,1),a)

PARTS = {}   # name -> dict(pieces=[(shape,color)], kind)
INST  = []   # placed instances

def part(name, pieces, kind="printed"):
    if not isinstance(pieces, list): pieces = [pieces]
    PARTS[name] = dict(pieces=pieces, kind=kind)

def place(pname, pos=(0,0,0), rot=0.0, body="base", ex=(0,0,0), label=None):
    INST.append(dict(part=pname, pos=tuple(pos), rot=rot, body=body, ex=tuple(ex),
                     name=f"{pname}_{sum(1 for i in INST if i['part']==pname)+1}"))

# ----------------------------------------------------------------------------
# FRAME
# ----------------------------------------------------------------------------
def extrusion(L):
    s = cq.Workplane("YZ").rect(EXT,EXT).extrude(L)
    for a in (0,90,180,270):
        s = s.cut(box(-1,L+1,-3.1,3.1,4,10.1).rotate((0,0,0),(1,0,0),a))
        s = s.cut(box(-1,L+1,-5.5,5.5,5.5,8.3).rotate((0,0,0),(1,0,0),a))
    s = s.cut(cylx(0,0,-1,L+1,2.1))
    return s.translate((-L/2,0,0))

FRAME_L = FRAME_Y1-FRAME_Y0
YMID = (FRAME_Y0+FRAME_Y1)/2
part("rail_2020_side", (rz(extrusion(FRAME_L),90), ALU), "bought")
part("rail_2020_cross", (extrusion(FRAME_W-2*EXT), ALU), "bought")
zr = FOOT_H+EXT/2
for sx in (-1,1):
    place("rail_2020_side", (sx*(FRAME_W/2-EXT/2), YMID, zr), ex=(sx*30,0,-45))
CROSS_Y = (FRAME_Y0+EXT/2, 0.0, FRAME_Y1-EXT/2)
for y in CROSS_Y:
    place("rail_2020_cross", (0,y,zr), ex=(0,0,-45))

brk = cq.Workplane("XZ").polyline([(0,0),(18,0),(0,18)]).close().extrude(16).translate((0,8,0))
brk = brk.cut(cyl(11,0,-1,6,2.7)).cut(cylx(0,11,-1,6,2.7))
part("corner_bracket", (brk, DGREY))
for y in CROSS_Y:
    for sx in (-1,1):
        # bracket in the inside corner between side rail and cross rail (top slot side)
        b_rot = 0 if sx<0 else 180
        # lies flat in XY plane: build variant rotated so legs run along X and Y
        pass
brk2 = cq.Workplane("XY").polyline([(0,0),(18,0),(0,18)]).close().extrude(16).translate((0,0,-8))
part("corner_bracket", (brk2, DGREY))
for y,sy in ((CROSS_Y[0],1),(CROSS_Y[1],1),(CROSS_Y[2],-1)):
    for sx in (-1,1):
        rot = {(-1,1):0,(1,1):90,(1,-1):180,(-1,-1):270}[(sx,sy)]
        place("corner_bracket", (sx*(FRAME_W/2-EXT), y+sy*EXT/2, zr), rot, ex=(0,0,-45))

foot = U(cyl(0,0,0,FOOT_H-2,14), cyl(0,0,FOOT_H-2,FOOT_H,11)).cut(cyl(0,0,-1,FOOT_H+1,2.7))
part("foot", (foot, RUBBER))
for sx in (-1,1):
    for y in (CROSS_Y[0], CROSS_Y[2]):
        place("foot", (sx*(FRAME_W/2-EXT/2), y, 0), ex=(sx*30,0,-75))

DECK_HOLES = []   # (x, y, dia)
for sx in (-1,1):
    for y in (FRAME_Y0+30, YMID-60, YMID+60, FRAME_Y1-30):
        DECK_HOLES.append((sx*(FRAME_W/2-EXT/2), y, 5.3))
for y in CROSS_Y:
    for x in (-90, 90):
        DECK_HOLES.append((x, y, 5.3))

# ----------------------------------------------------------------------------
# SERVO TOWERS + MG995
# ----------------------------------------------------------------------------
CX = SV_SHAFT_OFF   # body centre in tower frame (shaft axis at origin, body to +X)
def tower():
    h = TOWER_H; top = 8.0
    s = box(CX-34,CX+34,-17,17,0,h)
    s = s.cut(box(CX-30,CX+30,-13,13,-1,h-top))
    s = s.cut(box(CX-SV_L/2-0.4,CX+SV_L/2+0.4,-SV_W/2-0.3,SV_W/2+0.3,h-top-1,h+1))
    fl = box(CX-46,CX+46,-27,27,0,4).cut(box(CX-30,CX+30,-13,13,-1,5))
    s = s.union(fl)
    for sx in (-1,1):                       # gussets
        for sy in (-1,1):
            g = cq.Workplane("YZ").polyline([(17,4),(27,4),(17,22)]).close().extrude(4)
            g = g.translate((CX+sx*32-2,0,0))
            if sy<0: g = g.mirror("XZ")
            s = s.union(g)
    for sx in (-1,1):
        for sy in (-1,1):
            s = s.cut(cyl(CX+sx*SV_HOLE_X/2, sy*SV_HOLE_Y/2, h-top-1, h+1, 2.0))   # M3 heat-set
            s = s.cut(cyl(CX+sx*40, sy*21, -1, 5, 1.7))
    for sy in (-1,1):                       # cable / lightening windows
        w = box(CX-9,CX+9,sy*13-3 if sy>0 else -17-1, sy*17+1 if sy>0 else -13+3, -1, 14)
        s = s.cut(w)
        s = s.cut(cylx(0,0,0,1,1))  # no-op keep kernel happy
        win = cyly(CX, 0, 12 if sy>0 else -18, 18 if sy>0 else -12, 9).translate((0,0,14))
        s = s.cut(win)
        s = s.cut(box(CX-20,CX+20, 12.5 if sy>0 else -17.5, 17.5 if sy>0 else -12.5, 30, h-top-8))
    return s
part("servo_tower", (tower(), BLACK))

def mg995():
    body = box(CX-SV_L/2,CX+SV_L/2,-SV_W/2,SV_W/2,0,SV_H)
    tabs = box(CX-SV_TAB_L/2,CX+SV_TAB_L/2,-SV_W/2,SV_W/2,SV_TAB_Z,SV_TAB_Z+SV_TAB_T)
    for sx in (-1,1):
        for sy in (-1,1):
            tabs = tabs.cut(cyl(CX+sx*SV_HOLE_X/2, sy*SV_HOLE_Y/2, SV_TAB_Z-1, SV_TAB_Z+4, 2.2))
    body = U(body, tabs, cyl(0,0,SV_H,SV_H+2.0,6.5), cyl(CX+3,0,SV_H,SV_H+0.8,7.0))
    body = body.cut(box(CX-SV_L/2-1,CX+SV_L/2+1,-SV_W/2-1,SV_W/2+1,9.8,10.2).cut(box(CX-SV_L/2+0.3,CX+SV_L/2-0.3,-SV_W/2+0.3,SV_W/2-0.3,9,11)))
    body = body.cut(box(CX-SV_L/2-1,CX+SV_L/2+1,-SV_W/2-1,SV_W/2+1,31.8,32.2).cut(box(CX-SV_L/2+0.3,CX+SV_L/2-0.3,-SV_W/2+0.3,SV_W/2-0.3,31,33)))
    spline = cyl(0,0,SV_H+2.0,SV_H+5.6,2.9)
    lead = box(CX+SV_L/2,CX+SV_L/2+5,-3.5,3.5,3,5.5)
    label = box(CX-14,CX+14,-SV_W/2-0.15,-SV_W/2,12,30).union(box(CX-14,CX+14,SV_W/2,SV_W/2+0.15,12,30))
    return [(body,(0.10,0.10,0.11)),(spline,BRASS),(lead,(0.5,0.25,0.1)),(label,(0.75,0.75,0.72))]
part("MG995_servo", mg995(), "bought")

horn = U(cyl(0,0,SV_H+2.2,SV_HORN_TOP-2.5,4.5), cyl(0,0,SV_HORN_TOP-2.5,SV_HORN_TOP,10)).cut(cyl(0,0,0,SV_H+5.6,2.9)).cut(cyl(0,0,0,99,1.6))
for k in range(4):
    a = math.radians(45+90*k)
    horn = horn.cut(cyl(HORN_PCD/2*math.cos(a),HORN_PCD/2*math.sin(a),0,99,1.25))
part("servo_horn_25T", (horn, ALU), "bought")

t1h, t2h, B1h, B2h = ik(*HOME)
for sx, rot, th, body in ((-1,180,t1h,"p1"),(1,0,t2h,"p2")):
    ax = sx*D_PIVOT/2
    place("servo_tower", (ax,0,DECK_TOP), rot, ex=(sx*40,0,0))
    place("MG995_servo", (ax,0,SERVO_Z), rot, ex=(sx*40,0,55))
    place("servo_horn_25T", (ax,0,SERVO_Z), math.degrees(th), body, ex=(sx*40,0,80))
    for lx in (-40,40):
        for ly in (-21,21):
            x,y = (lx+CX, ly) if rot==0 else (-(lx+CX), -ly)
            DECK_HOLES.append((ax+x, y, 3.3))

# ----------------------------------------------------------------------------
# LINKS
# ----------------------------------------------------------------------------
def outline(L, ra, rb, t):
    s = cq.Workplane("XY").polyline([(0,ra),(L,rb),(L,-rb),(0,-ra)]).close().extrude(t)
    return U(s, cyl(0,0,0,t,ra), cyl(L,0,0,t,rb))

def proximal():
    s = outline(L1, 13, 9, PROX_T)
    s = s.cut(cyl(0,0,-1,PROX_T+1,3.5))
    for k in range(4):
        a = math.radians(45+90*k)
        s = s.cut(cyl(HORN_PCD/2*math.cos(a),HORN_PCD/2*math.sin(a),-1,PROX_T+1,1.65))
    s = s.cut(cyl(L1,0,-1,PROX_T+1,BRG_ID/2+0.05))
    s = s.cut(slot(24, L1-20, 7, -1, PROX_T+1))
    return s
part("proximal_link", (proximal(), DGREY))

def brg_boss_cut(s, x):
    s = s.cut(cyl(x,0,1.0,BOSS_H+1,(BRG_OD+BRG_FIT)/2))
    return s.cut(cyl(x,0,-1,2,4.0))

def distal_right():
    s = U(outline(L2, LINK_W/2, LINK_W/2, WEB_T), cyl(0,0,0,BOSS_H,10), cyl(L2,0,0,BOSS_H,10))
    s = brg_boss_cut(brg_boss_cut(s,0),L2)
    return s.cut(slot(22, L2-22, 6, -1, WEB_T+1))
def distal_left():
    s = U(outline(L2, LINK_W/2, LINK_W/2, WEB_T), cyl(0,0,0,BOSS_H,10), cyl(L2,0,0,WEB_T,10))
    s = brg_boss_cut(s,0)
    s = s.cut(cyl(L2,0,-1,WEB_T+1,2.6))
    for u in (28,36): s = s.cut(cyl(L2-u,0,-1,WEB_T+1,1.65))
    return s.cut(slot(22, L2-48, 6, -1, WEB_T+1))
part("distal_link_R", (distal_right(), DGREY))
part("distal_link_L", (distal_left(), DGREY))

brg = cyl(0,0,0,BRG_W,BRG_OD/2).cut(cyl(0,0,-1,BRG_W+1,BRG_ID/2))
brg = brg.cut(cyl(0,0,BRG_W-0.4,BRG_W+1,4.6).cut(cyl(0,0,0,9,3.3))).cut(cyl(0,0,-1,0.4,4.6).cut(cyl(0,0,-1,9,3.3)))
part("bearing_685ZZ", (brg, STEEL), "bought")

def m5_bolt(length, head_down=True):
    if head_down:
        return U(cyl(0,0,-5,0,4.25).cut(hexp(0,0,-6,-2,4.0)), cyl(0,0,0,length,2.5))
    return U(cyl(0,0,length,length+5,4.25).cut(hexp(0,0,length+2,length+6,4.0)), cyl(0,0,0,length,2.5))
nut = hexp(0,0,0,5,8.0).cut(cyl(0,0,-1,6,2.5))
part("M5_nyloc_nut", (nut, STEEL), "bought")
cap = cyl(0,0,0,7.5,6.6).cut(cyl(0,0,-1,5.6,4.9)).faces(">Z").edges().chamfer(1.0)
part("joint_cap", (cap, ORANGE))
ring = cyl(0,0,0,2,12.5).cut(cyl(0,0,-1,3,3.6))
for k in range(4):
    a = math.radians(45+90*k); ring = ring.cut(cyl(HORN_PCD/2*math.cos(a),HORN_PCD/2*math.sin(a),-1,3,2.9))
part("hub_ring", (ring, ORANGE))

def sleeve(h): return cyl(0,0,0,h,3.5).cut(cyl(0,0,-1,h+1,2.55))
part("elbow_bolt_M5x38", (m5_bolt(38), STEEL), "bought")
part("elbow_bolt_M5x26", (m5_bolt(26), STEEL), "bought")
part("pin_bolt_M5x30", (m5_bolt(30, False).translate((0,0,-3)), STEEL), "bought")
part("spacer_sleeve_14", (sleeve(14), ALU), "bought")
part("shim_2", (sleeve(2), STEEL), "bought")
part("shim_1", (sleeve(1), STEEL), "bought")

E = HOME
psi1 = math.degrees(math.atan2(E[1]-B1h[1], E[0]-B1h[0]))   # B1 -> E
psi2 = math.degrees(math.atan2(E[1]-B2h[1], E[0]-B2h[0]))
HEAD_ROT = psi1 + 180.0                                      # head u-axis: E -> B1

for A, th, body in ((A1,t1h,"p1"),(A2,t2h,"p2")):
    place("proximal_link", (A[0],A[1],ZA), math.degrees(th), body, ex=(0,0,105))
    place("hub_ring", (A[0],A[1],ZA+PROX_T), math.degrees(th), body, ex=(0,0,125))
# left elbow B1 (distal on layer 2)
place("elbow_bolt_M5x38", (*B1h,ZA), 0, "p1", ex=(0,0,85))
place("spacer_sleeve_14", (*B1h,ZA+PROX_T), 0, "p1", ex=(0,0,125))
place("distal_link_L", (*B1h,ZA+LAY2), psi1, "d1", ex=(0,0,190))
place("bearing_685ZZ", (*B1h,ZA+LAY2+1), 0, "d1", ex=(0,0,205))
place("bearing_685ZZ", (*B1h,ZA+LAY2+6), 0, "d1", ex=(0,0,215))
place("shim_1", (*B1h,ZA+LAY2+11), 0, "p1", ex=(0,0,225))
place("M5_nyloc_nut", (*B1h,ZA+LAY2+12), 0, "p1", ex=(0,0,235))
place("joint_cap", (*B1h,ZA+LAY2+11.6), 0, "p1", ex=(0,0,250))
# right elbow B2 (distal on layer 1)
place("elbow_bolt_M5x26", (*B2h,ZA), 0, "p2", ex=(0,0,85))
place("shim_2", (*B2h,ZA+PROX_T), 0, "p2", ex=(0,0,118))
place("distal_link_R", (*B2h,ZA+LAY1), psi2, "d2", ex=(0,0,150))
place("bearing_685ZZ", (*B2h,ZA+LAY1+1), 0, "d2", ex=(0,0,162))
place("bearing_685ZZ", (*B2h,ZA+LAY1+6), 0, "d2", ex=(0,0,170))
place("shim_1", (*B2h,ZA+LAY1+11), 0, "p2", ex=(0,0,180))
place("M5_nyloc_nut", (*B2h,ZA+LAY1+12), 0, "p2", ex=(0,0,188))
place("joint_cap", (*B2h,ZA+LAY1+11.6), 0, "p2", ex=(0,0,200))
# end-effector joint E (double shear: left distal ear / right distal bearings / carriage ear)
place("shim_2", (*E,ZA+PROX_T), 0, "d1", ex=(0,0,118))
place("bearing_685ZZ", (*E,ZA+LAY1+1), 0, "d2", ex=(0,0,162))
place("bearing_685ZZ", (*E,ZA+LAY1+6), 0, "d2", ex=(0,0,170))
place("shim_1", (*E,ZA+LAY1+11), 0, "d1", ex=(0,0,180))
place("pin_bolt_M5x30", (*E,ZA), 0, "d1", ex=(0,0,240))
place("M5_nyloc_nut", (*E,ZA-4), HEAD_ROT, "d1", ex=(0,0,-20))
place("joint_cap", (*E,ZA+LAY2+WEB_T), 0, "d1", ex=(0,0,262))

# ----------------------------------------------------------------------------
# PROBE HEAD   (head frame: u=+X from E toward B1, v=+Y, w=+Z, w=0 at ZA)
# ----------------------------------------------------------------------------
PIN_R  = RACK_MOD*PINION_T/2
SL_U0, SL_U1 = 16.0, 24.0            # slider core
PIT_U  = SL_U1 + 1.25*RACK_MOD       # rack pitch line
PIN_U  = PIT_U + PIN_R               # pinion / stepper shaft axis
PIN_W  = -27.0
SL_W0  = -40.0                       # slider bottom (retracted), head frame
SL_LEN = 48.0

def carriage():
    s = U(box(0,42,-11,11,-4,8), cyl(0,0,-4,8,11), box(24,40,-7,7,8,LAY2),
          box(9.3,26,-9,9,-28,-4), box(9.3,53,-9,-6,-38,-4))
    s = s.cut(cyl(0,0,-5,9,2.6)).cut(hexp(0,0,-5,1.2,8.2))
    s = s.cut(box(SL_U0-0.15,SL_U1+0.15,-5.15,5.15,-29,9))
    s = s.cut(box(SL_U1,26.1,-3.4,3.4,-29,-3.9))
    s = s.cut(cyly(PIN_U,PIN_W,-9.1,-5.9,4.8))
    s = s.cut(cyly(PIN_U-17.5,PIN_W+8,-9.1,-1,1.25)).cut(cyly(PIN_U+17.5,PIN_W+8,-9.1,-5.9,1.25))
    for u in (28,36): s = s.cut(cyl(u,0,LAY2-7,LAY2+1,2.0))
    s = s.cut(box(PIN_U-8.5,PIN_U+8.5,-11.1,-9,-4.1,-1.0))   # relief for stepper lead cap
    return s
part("head_carriage", (carriage(), BLACK))

def slider():
    s = U(box(SL_U0,SL_U1,-5,5,0,SL_LEN), box(7,SL_U0,-5,5,0,12), box(7,8.3,-9,9,0,23),
          box(-4.5,7,5.2,9,0,23), box(-4.5,7,-9,-5.2,0,23), box(2,8.3,-9,9,19,23))
    p = math.pi*RACK_MOD; m = RACK_MOD
    k = 0; c0 = (PIN_W-SL_W0) - 1.5*p      # pinion tooth sits in a rack gap at the retracted position
    while c0+k*p <= 35.2:
        c = c0+k*p
        t = cq.Workplane("XZ").polyline([(SL_U1,c-1.24*m),(SL_U1+2.25*m,c-0.42*m),(SL_U1+2.25*m,c+0.42*m),(SL_U1,c+1.24*m)]).close().extrude(6).translate((0,3,0))
        s = s.union(t); k += 1
    s = s.cut(cyl(5,0,18,24,1.25)).cut(cyly(1,8,5.1,9.1,1.25))
    return s
part("z_slider", (slider(), DGREY))

holder = box(-4.5,6.9,-5,5,-4,16).cut(cyl(0,0,-5,17,0.9)).cut(cylx(0,6,-4.6,0,1.25))
part("probe_holder", (holder, ORANGE))
pogo = [(cyl(0,0,-4,18,0.85), BRASS),
        (U(cyl(0,0,-9,-4,0.51), cyl(0,0,-11.2,-9,0.37),
           wp(cq.Solid.makeCone(0.03,0.37,0.8,cq.Vector(0,0,-12),cq.Vector(0,0,1)))), GOLD)]
part("pogo_pin_P75_with_R75_receptacle", pogo, "bought")
part("adjust_screw_M3", (U(cyl(5,0,16,23,1.5), cyl(5,0,23,26.5,3.5)), STEEL), "bought")
part("lock_thumbscrew_M3", (U(cyly(1,8,5.0,12,1.5), cyly(1,8,12,16,4.0)), BLACK), "bought")

def pinion():
    pts = []
    n = PINION_T; ra = PIN_R+RACK_MOD; rr = PIN_R-1.25*RACK_MOD
    for k in range(n):
        c = 360.0/n*k
        for da, r in ((-0.30,rr),(-0.11,ra),(0.11,ra),(0.30,rr)):
            a = math.radians(c+da*360.0/n)
            pts.append((r*math.cos(a), r*math.sin(a)))
    g = cq.Workplane("XZ").polyline(pts).close().extrude(6).translate((0,3,0))
    g = g.union(cyly(0,0,-4.5,-3,4.5)).cut(cyly(0,0,-5,4,2.5))
    return g.translate((PIN_U,0,PIN_W))
part("z_pinion_12T_m1", (pinion(), ORANGE))

def stepper():   # 28BYJ-48 in head frame, shaft at (PIN_U, PIN_W), body on -v side of motor plate
    cu, cw = PIN_U, PIN_W+8.0
    f = -9.0
    body = cyly(cu,cw,f-19,f,14)
    ears = cq.Workplane("XZ").center(cu,cw).slot2D(42,7).extrude(0.8).translate((0,f,0))
    for su in (-1,1): ears = ears.cut(cyly(cu+su*17.5,cw,f-1,f+0.1,2.1))
    body = U(body, ears, cyly(PIN_U,PIN_W,f,f+1.5,4.5))
    capb = box(cu-7.3,cu+7.3,f-17,f-0.8,cw+12,cw+17)
    shaft = cyly(PIN_U,PIN_W,f,f+10,2.5)
    return [(body,(0.66,0.67,0.69)),(capb,SBLUE),(shaft,BRASS)]
part("28BYJ-48_stepper", stepper(), "bought")
part("M3x8_screw", (U(cyly(0,0,-3,0,2.75), cyly(0,0,0,8,1.5)), STEEL), "bought")
part("M3x12_screw", (U(cyl(0,0,0,3,2.75), cyl(0,0,-12,0,1.5)), STEEL), "bought")

hp = (E[0],E[1],ZA)
place("head_carriage", hp, HEAD_ROT, "d1", ex=(0,0,60))
place("28BYJ-48_stepper", hp, HEAD_ROT, "d1", ex=(0,0,60), )
INST[-1]["exl"] = (0,-45,0)
place("z_pinion_12T_m1", hp, HEAD_ROT, "pin", ex=(0,0,60)); INST[-1]["exl"] = (0,30,0)
for su in (-1,1):
    hx = PIN_U+su*17.5
    c, s_ = math.cos(math.radians(HEAD_ROT)), math.sin(math.radians(HEAD_ROT))
    place("M3x8_screw", (E[0]+hx*c-(-9.8)*s_, E[1]+hx*s_+(-9.8)*c, ZA+PIN_W+8), HEAD_ROT, "d1", ex=(0,0,60)); INST[-1]["exl"]=(0,-70,0)
for u in (28,36):
    c, s_ = math.cos(math.radians(HEAD_ROT)), math.sin(math.radians(HEAD_ROT))
    place("M3x12_screw", (E[0]+u*c, E[1]+u*s_, ZA+LAY2+WEB_T), 0, "d1", ex=(0,0,250))
zp = (E[0],E[1],ZA+SL_W0)
place("z_slider", zp, HEAD_ROT, "z", ex=(0,0,0))
place("probe_holder", zp, HEAD_ROT, "z", ex=(0,0,0)); INST[-1]["exl"]=(-35,0,0)
place("pogo_pin_P75_with_R75_receptacle", zp, HEAD_ROT, "z", ex=(0,0,-25)); INST[-1]["exl"]=(-35,0,0)
place("adjust_screw_M3", zp, HEAD_ROT, "z", ex=(0,0,22))
place("lock_thumbscrew_M3", zp, HEAD_ROT, "z", ex=(0,0,0)); INST[-1]["exl"]=(0,30,0)

# ----------------------------------------------------------------------------
# PCB PLATFORM
# ----------------------------------------------------------------------------
BC = (0.0, WS_YC)
bed = box(-BED_W/2,BED_W/2,-BED_D/2,BED_D/2,0,BED_T).edges("|Z").fillet(6)
for sx in (-1,1):
    for sy in (-1,1):
        bed = bed.cut(cyl(sx*(BED_W/2-8), sy*(BED_D/2-8), -1, BED_T+1, 1.7)).cut(cyl(sx*(BED_W/2-8), sy*(BED_D/2-8), BED_T-2, BED_T+1, 3.1))
        DECK_HOLES.append((BC[0]+sx*(BED_W/2-8), BC[1]+sy*(BED_D/2-8), 3.3))
DOWELS = ((-75,-40),(75,40)); FIXSCR = ((-75,40),(75,-40))
for x,y in DOWELS: bed = bed.cut(cyl(x,y,1,BED_T+1,2.0))
for x,y in FIXSCR: bed = bed.cut(cyl(x,y,-1,BED_T+1,2.0))
part("pcb_bed", (bed, BLACK))
place("pcb_bed", (BC[0],BC[1],DECK_TOP), ex=(0,60,20))
part("dowel_pin_4x10", (cyl(0,0,0,10,2.0), STEEL), "bought")
for x,y in DOWELS: place("dowel_pin_4x10", (BC[0]+x,BC[1]+y,DECK_TOP+1), ex=(0,60,40))

def fixture():
    s = box(-BED_W/2,BED_W/2,-BED_D/2,BED_D/2,0,FIX_T).edges("|Z").fillet(6)
    x = -80
    while x <= 80:
        s = s.cut(box(x-0.3,x+0.3,-BED_D/2+4,BED_D/2-4,FIX_T-0.5,FIX_T+1)); x += 10
    y = -60
    while y <= 60:
        s = s.cut(box(-BED_W/2+4,BED_W/2-4,y-0.3,y+0.3,FIX_T-0.5,FIX_T+1)); y += 10
    px, py = PCB_W/2, PCB_D/2
    s = U(s, box(-px-6,10,-py-6,-py,FIX_T,FIX_T+5.2), box(-px,10,-py,-py+2,FIX_T,FIX_T+LEDGE_H),
          box(-px-6,-px,-py-6,0,FIX_T,FIX_T+5.2), box(-px,-px+2,-py,0,FIX_T,FIX_T+LEDGE_H))
    for sy in (-22,22):   # X slots for right-hand clamps (M3 + captive nut track underneath)
        s = s.cut(slot(32,80,3.4,-1,FIX_T+1).translate((0,sy,0))).cut(slot(32,80,6.2,-1,2.8).translate((0,sy,0)))
    for sx in (-22,22):   # Y slots for front clamps
        s = s.cut(rz(slot(8,62,3.4,-1,FIX_T+1),90).translate((sx,0,0))).cut(rz(slot(8,62,6.2,-1,2.8),90).translate((sx,0,0)))
    s = s.cut(cyl(DOWELS[0][0],DOWELS[0][1],-1,FIX_T+1,2.05))
    s = s.cut(slot(-2,2,4.1,-1,FIX_T+1).translate(DOWELS[1]+(0,)))
    for x,y in FIXSCR: s = s.cut(cyl(x,y,-1,FIX_T+1,1.7))
    return s
part("pcb_fixture", (fixture(), DGREY))
place("pcb_fixture", (BC[0],BC[1],DECK_TOP+BED_T), ex=(0,60,50))

thumb = U(cyl(0,0,0,5,5.0), cyl(0,0,-8,0,1.5))
for k in range(12):
    a = math.radians(30*k); thumb = thumb.cut(cyl(5.3*math.cos(a),5.3*math.sin(a),0.8,6,0.9))
part("thumbscrew_M3", (thumb, BLACK), "bought")
for x,y in FIXSCR: place("thumbscrew_M3", (BC[0]+x,BC[1]+y,FIX_TOP), ex=(0,60,95))

def clamp():   # PCB edge at x=0, board on -x side
    s = U(box(-2,24,-6,6,0,LEDGE_H), box(0,24,-6,6,LEDGE_H,LEDGE_H+PCB_T+1.2),
          box(-1.2,0,-6,6,LEDGE_H+PCB_T+0.1,LEDGE_H+PCB_T+1.2))
    return s.cut(slot(7,19,3.4,-1,10))
part("pcb_clamp", (clamp(), (0.42,0.43,0.46)))
CL = [((PCB_W/2, -22),0),((PCB_W/2,22),0),((-22,PCB_D/2),90),((22,PCB_D/2),90)]
for (x,y),r in CL:
    place("pcb_clamp", (BC[0]+x,BC[1]+y,FIX_TOP), r, ex=(0,60,80))
    tx,ty = (x+13,y) if r==0 else (x,y+13)
    place("thumbscrew_M3", (BC[0]+tx,BC[1]+ty,FIX_TOP+LEDGE_H+PCB_T+1.2), ex=(0,60,100))

def dut():
    b = box(-PCB_W/2,PCB_W/2,-PCB_D/2,PCB_D/2,0,PCB_T)
    pads = None
    for i in range(9):
        for j in range(7):
            p = cyl(-40+10*i,-30+10*j,PCB_T,PCB_T+0.06,0.9)
            pads = p if pads is None else pads.union(p)
    ics = U(box(-7,7,-7,7,PCB_T,PCB_T+1.4).translate((-15,5,0)), box(-3,3,-5,5,PCB_T,PCB_T+1.6).translate((15,15,0)),
            box(-4,4,-2.5,2.5,PCB_T,PCB_T+1.5).translate((25,-15,0)), box(-2.5,2.5,-2.5,2.5,PCB_T,PCB_T+1.0).translate((-35,-25,0)))
    conn = box(-12,12,-3,3,PCB_T,PCB_T+6).translate((5,-35,0))
    return [(b,GREEN),(pads,GOLD),(ics,(0.06,0.06,0.06)),(conn,WHITE)]
part("DUT_demo_PCB_100x80", dut(), "bought")
place("DUT_demo_PCB_100x80", (BC[0],BC[1],FIX_TOP+LEDGE_H), ex=(0,60,120))

# ----------------------------------------------------------------------------
# ELECTRONICS ENCLOSURE
# ----------------------------------------------------------------------------
EX0, EX1 = -ENC_W/2, ENC_W/2
FL = ENC_WALL; ST = 5.0     # floor, standoff height
P_LM  = (58.0, -62.0)
P_CAP = (22.0, -62.0)
P_GLY = (-12.0, ENC_Y0+ENC_WALL+0.6+25.4)
P_ULN = (-58.0, -62.0)
P_JACK = (94.0, 19.0)       # x, z above deck
LM_HOLES  = ((-15.5,7.5),(15.5,-7.5))
ULN_HOLES = tuple((sx*14.9, sy*13.4) for sx in (-1,1) for sy in (-1,1))
SERVO_CABLE_X = (-(D_PIVOT/2+CX), D_PIVOT/2+CX)
HEAD_CABLE_X = -98.0

def boss(x,y,h=ST,r=3.4,p=1.25): return cyl(x,y,FL,FL+h,r).cut(cyl(x,y,FL+0.6,FL+h+1,p))
def tray():
    s = box(EX0,EX1,ENC_Y0,ENC_Y1,0,ENC_H).edges("|Z").fillet(4)
    s = s.cut(box(EX0+ENC_WALL,EX1-ENC_WALL,ENC_Y0+ENC_WALL,ENC_Y1-ENC_WALL,FL,ENC_H+1).edges("|Z").fillet(2))
    for sx in (-1,1):       # mounting ears + lid posts
        for y in (ENC_Y0+14, ENC_Y1-14):
            ear = box(-7,7,-7,7,0,3).edges("|Z").fillet(3).cut(cyl(0,0,-1,4,1.7)).translate((sx*(ENC_W/2+6),y,0))
            s = s.union(ear); DECK_HOLES.append((sx*(ENC_W/2+6), y, 3.3))
        for y in (ENC_Y0+ENC_WALL+3, ENC_Y1-ENC_WALL-3):
            x = sx*(ENC_W/2-ENC_WALL-3)
            s = s.union(cyl(x,y,FL,ENC_H-2.6,3.6)).cut(cyl(x,y,ENC_H-10,ENC_H+1,2.0))
    for dx,dy in LM_HOLES: s = s.union(boss(P_LM[0]+dx,P_LM[1]+dy))
    for dx,dy in ULN_HOLES: s = s.union(boss(P_ULN[0]+dx,P_ULN[1]+dy))
    # Glyph C3: four corner cradles + retaining lip (no reliance on board mounting holes)
    gx, gy = P_GLY
    for sx in (-1,1):
        for sy in (-1,1):
            c = box(-3,3,-3,3,FL,FL+ST+3.2).translate((gx+sx*11.4, gy+sy*25.4,0))
            c = c.cut(box(-11.6,11.6,-25.6,25.6,FL+ST,FL+ST+9).translate((gx,gy,0)))
            s = s.union(c)
    # capacitor cradle with cable-tie slot
    cx, cy = P_CAP
    cr = box(cx-7,cx+7,cy-6,cy+6,FL,FL+6).cut(cyly(cx,FL+ST+3.5,cy-7,cy+7,5.1)).cut(box(cx-8,cx+8,cy-1.6,cy+1.6,FL,FL+1.6))
    s = s.union(cr)
    # wiring channel along the front wall: comb posts
    for x in range(-100,101,20):
        if abs(x-gx)<14: continue
        s = s.union(box(x-1,x+1,ENC_Y1-ENC_WALL-10.5,ENC_Y1-ENC_WALL-8.5,FL,FL+12))
    # openings
    s = s.cut(cyly(P_JACK[0],P_JACK[1],ENC_Y0-1,ENC_Y0+ENC_WALL+1,JACK_HOLE/2+0.1))
    s = s.cut(box(gx-5,gx+5,ENC_Y0-1,ENC_Y0+ENC_WALL+1,FL+ST+0.9,FL+ST+5.6))        # USB-C
    for x in SERVO_CABLE_X:
        s = s.cut(box(x-8,x+8,ENC_Y1-ENC_WALL-1,ENC_Y1+1,FL,14)).cut(cyly(x,14,ENC_Y1-ENC_WALL-1,ENC_Y1+1,8))
    s = s.cut(box(HEAD_CABLE_X-6,HEAD_CABLE_X+6,ENC_Y1-ENC_WALL-1,ENC_Y1+1,ENC_H-12,ENC_H+1))
    for k in range(7):      # side vents
        for sx in (-1,1):
            s = s.cut(box(sx*ENC_W/2-3,sx*ENC_W/2+3,ENC_Y0+12+k*5.2,ENC_Y0+14.2+k*5.2,10,ENC_H-8))
    return s
part("electronics_tray", (tray(), BLACK))
place("electronics_tray", (0,0,DECK_TOP), ex=(0,-70,0))

def lid():
    s = box(EX0,EX1,ENC_Y0,ENC_Y1,ENC_H,ENC_H+2.4).edges("|Z").fillet(4)
    rim = box(EX0+ENC_WALL+0.25,EX1-ENC_WALL-0.25,ENC_Y0+ENC_WALL+0.25,ENC_Y1-ENC_WALL-0.25,ENC_H-2.5,ENC_H).edges("|Z").fillet(2)
    rim = rim.cut(box(EX0+ENC_WALL+1.9,EX1-ENC_WALL-1.9,ENC_Y0+ENC_WALL+1.9,ENC_Y1-ENC_WALL-1.9,ENC_H-3,ENC_H+0.1))
    for sx in (-1,1):
        for y in (ENC_Y0+ENC_WALL+3, ENC_Y1-ENC_WALL-3):
            rim = rim.cut(cyl(sx*(ENC_W/2-ENC_WALL-3), y, ENC_H-3, ENC_H+1, 4.2))
    s = s.union(rim)
    for sx in (-1,1):
        for y in (ENC_Y0+ENC_WALL+3, ENC_Y1-ENC_WALL-3):
            s = s.cut(cyl(sx*(ENC_W/2-ENC_WALL-3), y, ENC_H-1, ENC_H+3, 1.7))
    for k in range(8):
        s = s.cut(box(P_LM[0]-24+k*6.5,P_LM[0]-21.5+k*6.5,P_LM[1]-12,P_LM[1]+12,ENC_H-1,ENC_H+3))
    s = s.cut(box(HEAD_CABLE_X-6,HEAD_CABLE_X+6,ENC_Y1-ENC_WALL-2,ENC_Y1+1,ENC_H-3,ENC_H+3))
    return s
part("electronics_lid", (lid(), DGREY))
place("electronics_lid", (0,0,DECK_TOP), ex=(0,-70,95))

def glyph():   # PCBCUPID Glyph C3, 50.8 x 22.8 x 1.6, long axis Y, USB-C at -Y
    b = box(-11.4,11.4,-25.4,25.4,0,1.6)
    usb = box(-4.5,4.5,-26.0,-18.6,1.6,4.8)
    mod = box(-6.6,6.6,7.0,23.6,1.6,4.0)
    ant = box(-6.6,6.6,23.6,25.2,1.6,2.4)
    jst = box(3.0,10.6,-17.5,-11.5,1.6,6.6)
    hdr = U(box(-11.2,-8.7,-20.3,20.3,1.6,4.1), box(8.7,11.2,-20.3,20.3,1.6,4.1))
    pins = None
    for sx in (-1,1):
        for k in range(16):
            p = box(-0.32,0.32,-0.32,0.32,4.1,10.0).translate((sx*9.95,-19.05+2.54*k,0))
            pins = p if pins is None else pins.union(p)
    btn = U(box(-2,2,-12,-9,1.6,3.2), box(-2,2,-5,-2,1.6,3.2))
    return [(b,PCBBLK),(usb,SILVER),(mod,SILVER),(ant,(0.15,0.15,0.15)),(jst,WHITE),(hdr,(0.05,0.05,0.05)),(pins,GOLD),(btn,(0.6,0.6,0.6))]
part("GLYPH_C3_ESP32-C3_board", glyph(), "bought")
place("GLYPH_C3_ESP32-C3_board", (P_GLY[0],P_GLY[1],DECK_TOP+FL+ST), ex=(0,-70,45))

def uln():     # ULN2003 driver board 35 x 32
    b = box(-17.5,17.5,-16,16,0,1.6)
    for dx,dy in ULN_HOLES: b = b.cut(cyl(dx,dy,-1,3,1.5))
    ic = box(-9.8,9.8,-3.3,3.3,1.6,5.4).translate((-1,2,0))
    xh = box(-7.3,7.3,-2.9,2.9,1.6,8.6).translate((-1,-9.5,0)).cut(box(-6.3,6.3,-2.0,2.0,3,9).translate((-1,-9.5,0)))
    leds = None
    for k in range(4):
        l = cyl(-7+4.5*k,10,1.6,5.0,1.5); leds = l if leds is None else leds.union(l)
    hd = U(box(11.5,14.1,-5.1,5.1,1.6,4.1), box(-5.1,0,12.2,14.8,1.6,4.1).translate((16-5,-1.5,0)))
    pins = None
    for k in range(4):
        p = box(-0.32,0.32,-0.32,0.32,4.1,10).translate((12.8,-3.81+2.54*k,0)); pins = p if pins is None else pins.union(p)
    return [(b,GREEN),(ic,(0.06,0.06,0.06)),(xh,WHITE),(leds,RED),(hd,(0.05,0.05,0.05)),(pins,GOLD)]
part("ULN2003_driver_board", uln(), "bought")
place("ULN2003_driver_board", (P_ULN[0],P_ULN[1],DECK_TOP+FL+ST), ex=(0,-70,45))

def lm2596():  # 43.2 x 21
    b = box(-21.6,21.6,-10.5,10.5,0,1.6)
    for dx,dy in LM_HOLES: b = b.cut(cyl(dx,dy,-1,3,1.5))
    ind = box(-6,6,-6,6,1.6,8.6).edges("|Z").fillet(1.5).translate((7.5,1.5,0))
    caps = U(cyl(-16.5,-4.5,1.6,12.1,4.0), cyl(17,-5,1.6,12.1,4.0))
    ic = box(-5,5,-4.5,4.5,1.6,6.0).translate((-6.5,-3.5,0))
    pot = box(-4.75,4.75,-2.4,2.4,1.6,11.6).translate((-6,7.2,0))
    scr = cyl(-9.5,7.2,11.6,12.4,1.1)
    term = U(box(-21.4,-18.4,2,9,1.6,1.9), box(18.4,21.4,2,9,1.6,1.9))
    return [(b,BLUE),(ind,(0.2,0.2,0.21)),(caps,SILVER),(ic,(0.06,0.06,0.06)),(pot,SBLUE),(scr,BRASS),(term,SILVER)]
part("LM2596_buck_module", lm2596(), "bought")
place("LM2596_buck_module", (P_LM[0],P_LM[1],DECK_TOP+FL+ST), ex=(0,-70,45))

def capacitor():   # 220 uF / 50 V radial, 10 x 17, laid in cradle along Y
    z = FL+ST+3.5
    can = cyly(0,z,-8.5,8.5,5.0)
    stripe = cyly(0,z,-6,6,5.05).cut(box(-9,9,-9,9,z-9,z+3.6))
    top = cyly(0,z,8.5,8.7,4.4)
    legs = U(cyly(-2.5,z,-13.5,-8.5,0.3), cyly(2.5,z,-13.5,-8.5,0.3))
    return [(can,(0.08,0.08,0.10)),(stripe,(0.75,0.75,0.75)),(top,SILVER),(legs,SILVER)]
part("capacitor_220uF_50V", capacitor(), "bought")
place("capacitor_220uF_50V", (P_CAP[0],P_CAP[1],DECK_TOP), ex=(0,-70,45))

def jack():    # panel-mount 5.5 x 2.1 DC jack, axis along Y, panel outer face at y=0 (outside is -Y)
    barrel = cyly(0,0,-0.01,14,JACK_HOLE/2).cut(cyly(0,0,-3,9,3.2))
    fl = cyly(0,0,-2.2,0,6.0).cut(cyly(0,0,-3,1,3.2))
    pin = cyly(0,0,-1.5,8,1.0)
    nutj = wp(cq.Workplane("XZ").polygon(6,12.7).extrude(-2.2).val()).translate((0,ENC_WALL,0)).cut(cyly(0,0,0,9,JACK_HOLE/2))
    lugs = U(box(-2.5,-1.5,14,19,-1.5,1.5), box(1.5,2.5,14,19,-1.5,1.5))
    return [(barrel,(0.08,0.08,0.08)),(fl,(0.08,0.08,0.08)),(pin,SILVER),(nutj,SILVER),(lugs,SILVER)]
part("DC_jack_panel_mount_5.5x2.1", jack(), "bought")
place("DC_jack_panel_mount_5.5x2.1", (P_JACK[0],ENC_Y0,DECK_TOP+P_JACK[1]), ex=(0,-110,0))

# ----------------------------------------------------------------------------
# DECK (cut last, once all mounting holes are known)
# ----------------------------------------------------------------------------
deck = box(-FRAME_W/2,FRAME_W/2,FRAME_Y0,FRAME_Y1,0,DECK_T).edges("|Z").fillet(8)
for x,y,dia in DECK_HOLES: deck = deck.cut(cyl(x,y,-1,DECK_T+1,dia/2))
part("deck_plate", (deck, DGREY))
place("deck_plate", (0,0,FOOT_H+EXT), ex=(0,0,-22))

# ----------------------------------------------------------------------------
# exploded-view offsets (purely presentational)
# ----------------------------------------------------------------------------
_PLAT = {"pcb_bed":12,"dowel_pin_4x10":24,"pcb_fixture":32,"pcb_clamp":50,"DUT_demo_PCB_100x80":66,"thumbscrew_M3":84}
_ENC = {"electronics_tray":0,"GLYPH_C3_ESP32-C3_board":42,"ULN2003_driver_board":42,"LM2596_buck_module":42,"capacitor_220uF_50V":42,"electronics_lid":95}
_HEAD = {"head_carriage":95,"28BYJ-48_stepper":95,"z_pinion_12T_m1":95,"M3x8_screw":95,"z_slider":58,"probe_holder":58,"pogo_pin_P75_with_R75_receptacle":30,"adjust_screw_M3":84,"lock_thumbscrew_M3":58}
for i in INST:
    p = i["part"]
    if p in _PLAT: i["ex"] = (0,0,_PLAT[p])
    elif p in _ENC: i["ex"] = (0,0,_ENC[p])
    elif p.startswith("DC_jack"): i["ex"] = (0,-45,0)
    elif p in _HEAD: i["ex"] = (0,0,_HEAD[p])
    elif p in ("rail_2020_side","rail_2020_cross","corner_bracket"): i["ex"] = (0,0,-50)
    elif p == "foot": i["ex"] = (0,0,-85)
    elif p == "deck_plate": i["ex"] = (0,0,-22)
    elif p == "servo_tower": i["ex"] = (0,0,0)
    elif p == "MG995_servo": i["ex"] = (0,0,60)
    elif p == "servo_horn_25T": i["ex"] = (0,0,95)
    elif p == "M5_nyloc_nut" and i["ex"][2] < 0: i["ex"] = (0,0,72)
    elif i["body"] in ("p1","p2","d1","d2"): i["ex"] = (0,0,i["ex"][2]+50)

# ----------------------------------------------------------------------------
# OUTPUT
# ----------------------------------------------------------------------------
def loc(i, k=0.0):
    x,y,z = i["pos"]; ex = i["ex"]; exl = i.get("exl",(0,0,0))
    a = math.radians(i["rot"])
    lx = exl[0]*math.cos(a)-exl[1]*math.sin(a); ly = exl[0]*math.sin(a)+exl[1]*math.cos(a)
    return cq.Location(cq.Vector(x+k*(ex[0]+lx), y+k*(ex[1]+ly), z+k*(ex[2]+exl[2])), cq.Vector(0,0,1), i["rot"])

def assembly(k=0.0):
    a = cq.Assembly(name="flying_probe_5bar")
    for i in INST:
        sub = cq.Assembly(name=i["name"])
        for n,(sh,col) in enumerate(PARTS[i["part"]]["pieces"]):
            sub.add(sh, name=f"{i['name']}_{n}", color=cq.Color(*col))
        a.add(sub, name=i["name"], loc=loc(i,k))
    return a

def world_shape(i):
    c = cq.Compound.makeCompound([sh.val() for sh,_ in PARTS[i["part"]]["pieces"]])
    return c.located(loc(i))

if __name__ == "__main__":
    os.makedirs(OUT+"/parts", exist_ok=True)
    what = sys.argv[1:] or ["mesh","step","parts"]
    print(f"ZA={ZA:.1f}  servo_z={SERVO_Z:.1f}  tower_h={TOWER_H:.1f}  pcb_top={PCB_TOP:.1f}")
    print(f"home: t1={math.degrees(t1h):.1f} t2={math.degrees(t2h):.1f}")
    if "mesh" in what:
        meshes = {}
        for n,p in PARTS.items():
            if not any(i["part"]==n for i in INST): continue
            ps = []
            for sh,col in p["pieces"]:
                v,t = sh.val().tessellate(0.04, 0.25)
                ps.append(dict(c=col, v=[round(c,3) for q in v for c in (q.x,q.y,q.z)], t=[c for q in t for c in q]))
            meshes[n] = dict(kind=p["kind"], pieces=ps)
        inst = [dict(part=i["part"], name=i["name"], pos=i["pos"], rot=i["rot"], body=i["body"], ex=i["ex"], exl=i.get("exl",(0,0,0))) for i in INST]
        kin = dict(d=D_PIVOT,L1=L1,L2=L2,home=HOME,ws=[WS_W,WS_H,WS_YC],za=ZA,travel=Z_TRAVEL,clear=PROBE_CLEAR,
                   pin=[PIN_U,PIN_W,PIN_R],pcb_top=PCB_TOP,deck_top=DECK_TOP)
        json.dump(dict(meshes=meshes, inst=inst, kin=kin), open(OUT+"/meshes.json","w"))
        print("meshes ok", len(meshes), "parts", len(INST), "instances")
    if "step" in what:
        assembly(0).save(OUT+"/flying_probe_5bar_assembly.step")
        assembly(1).save(OUT+"/flying_probe_5bar_exploded.step")
        print("step ok")
    if "parts" in what:
        for n,p in PARTS.items():
            if not any(i["part"]==n for i in INST): continue
            c = cq.Compound.makeCompound([sh.val() for sh,_ in p["pieces"]])
            sub = "printed" if p["kind"]=="printed" else "purchased_reference"
            os.makedirs(f"{OUT}/parts/{sub}", exist_ok=True)
            cq.exporters.export(wp(c), f"{OUT}/parts/{sub}/{n}.step")
            if p["kind"]=="printed": cq.exporters.export(wp(c), f"{OUT}/parts/{sub}/{n}.stl", tolerance=0.02, angularTolerance=0.2)
        print("parts ok")
