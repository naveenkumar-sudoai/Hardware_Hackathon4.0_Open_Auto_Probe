// Machine geometry and kinematics, taken from cad/flying_probe_5bar_final_assembly.step.
// The firmware (src/kinematics.h) uses the same numbers: change both together.
//
// Machine frame, mm, seen from above: origin midway between arm A's two servos,
// +y towards arm B, z up from the deck. Arm B is arm A turned 180 deg about (0, 150).
//
// Each arm is a five-bar linkage in its own frame (origin midway between its
// servos, +y towards the board): left servo at (-50, 0), right servo at (+50, 0),
// proximal links 100 mm, distal links 140 mm, joined at the head pivot P.
// The head carriage is bolted to the LEFT distal link, so the head turns with
// that link; the probe tip sits at a fixed offset in that link's frame
// (x along the link from the left elbow towards P, origin at P).
(function (G) {
  const DEG = Math.PI / 180;

  const M = {
    BASE_HALF: 50,
    L1: 100,
    L2: 140,
    ARM_B_Y: 300,                    // arm B's base is at machine y = 300, turned 180 deg
    // CAD pose (servos at their home pulse): proximal angles in the arm frame.
    HOME_THETA_DEG: [142.3657, 37.6343],
    // Probe tip relative to P in the left-distal-link frame. From CAD: P (0,115),
    // link angle 22.6606 deg, tip (3.89, 129.05).
    TIP_OFFSET: null,
    // Z (both 28BYJ-48 steppers turn together): 12T module-1 pinion on a rack.
    HALF_STEPS_PER_TURN: 4076,
    PINION_PITCH_DIAMETER: 12,
    TIP_Z_UP: 29.59,                 // tip height when the slider is fully up (CAD)
    FIXTURE_FLOOR_Z: 12.0,           // underside of the PCB on the fixture ledge
    DATUM: [-50, 110],               // fence corner: board's lower-left corner goes here
    POCKET: [100, 80],               // largest board the fixture takes
    // Servo pulse mapping (defaults; the firmware's calibration overrides them).
    US_PER_DEG: 10,
    HOME_US: 1500,
    MIN_US: 600,
    MAX_US: 2400,
    // Workspace limits.
    MIN_ELBOW_DEG: 10,               // proximal-distal angle must stay away from 0 / 180
    MIN_HEAD_DEG: 25,                // angle between the two distal links at P
    MAX_HEAD_DEG: 155,
    // Collision model: outlines (from above) of the head's parts, from CAD (tools/head_hulls.py),
    // in the left-distal-link frame (origin P), mm. Convex, counter-clockwise.
    HEAD_POLYS: [
      [[-53.0,6.0],[-42.0,-11.0],[0.0,-11.0],[2.18,-10.78],[6.2,-9.09],[8.25,-7.28],[10.24,-4.02],[10.91,-1.37],[10.91,1.37],[10.24,4.02],[8.25,7.28],[6.2,9.09],[2.18,10.78],[-0.0,11.0],[-42.0,11.0],[-53.0,9.0]],   // carriage
      [[-52.25,9.0],[-38.24,-3.0],[-24.26,-3.0],[-10.25,9.0],[-10.25,9.8],[-17.25,28.0],[-45.25,28.0],[-52.25,9.8]],   // stepper
      [[-26.25,-3.0],[-24.0,-5.0],[-8.3,-9.0],[4.5,-9.0],[4.5,9.0],[-8.3,9.0],[-24.0,5.0],[-26.25,3.0]],   // slider
      [[-6.9,-5.0],[4.5,-5.0],[13.0,-0.3],[13.0,12.05],[4.9,12.05],[-6.9,5.0]],   // holder
    ],
    LINK_HALF_WIDTH: 7,              // distal plates are 14 mm wide
    CLEARANCE: 1.5,                  // gap kept between the heads (the app's planner sets it)
  };
  {
    const phi = 22.6606 * DEG, dx = 3.89, dy = 129.05 - 115;
    M.TIP_OFFSET = [dx * Math.cos(phi) + dy * Math.sin(phi), -dx * Math.sin(phi) + dy * Math.cos(phi)];
  }
  M.HALF_STEPS_PER_MM = M.HALF_STEPS_PER_TURN / (Math.PI * M.PINION_PITCH_DIAMETER);

  // ---------- Frames ----------
  // arm: 0 = A, 1 = B. Arm frame <-> machine frame (the map is its own inverse).
  function toMachine(arm, p) { return arm === 0 ? [p[0], p[1]] : [-p[0], M.ARM_B_Y - p[1]]; }
  const toArm = toMachine;

  const rot = (v, a) => [v[0] * Math.cos(a) - v[1] * Math.sin(a), v[0] * Math.sin(a) + v[1] * Math.cos(a)];
  const add = (a, b) => [a[0] + b[0], a[1] + b[1]];
  const sub = (a, b) => [a[0] - b[0], a[1] - b[1]];
  const len = (v) => Math.hypot(v[0], v[1]);

  // ---------- Kinematics (arm frame, radians) ----------
  // Forward: proximal angles -> elbows, head pivot, tip. null if the links cannot close.
  function forward(thL, thR) {
    const SL = [-M.BASE_HALF, 0], SR = [M.BASE_HALF, 0];
    const EL = add(SL, [M.L1 * Math.cos(thL), M.L1 * Math.sin(thL)]);
    const ER = add(SR, [M.L1 * Math.cos(thR), M.L1 * Math.sin(thR)]);
    const d = sub(ER, EL), dl = len(d);
    if (dl > 2 * M.L2 || dl < 1e-6) return null;
    const h = Math.sqrt(M.L2 * M.L2 - (dl / 2) * (dl / 2));
    const mid = add(EL, [d[0] / 2, d[1] / 2]);
    // The head is on the left of EL -> ER (away from the base).
    const P = add(mid, [(-d[1] / dl) * h, (d[0] / dl) * h]);
    const phiL = Math.atan2(P[1] - EL[1], P[0] - EL[0]);
    const tip = add(P, rot(M.TIP_OFFSET, phiL));
    return { EL, ER, P, phiL, tip };
  }

  // Inverse for the head pivot. Returns angles and a reason when out of range.
  function inverseHead(P) {
    const SL = [-M.BASE_HALF, 0], SR = [M.BASE_HALF, 0];
    const side = (S, sign) => {
      const v = sub(P, S), d = len(v);
      const c = (M.L1 * M.L1 + d * d - M.L2 * M.L2) / (2 * M.L1 * d);
      if (!(c > -1 && c < 1)) return null;
      return Math.atan2(v[1], v[0]) + sign * Math.acos(c);
    };
    const thL = side(SL, +1), thR = side(SR, -1);
    if (thL === null || thR === null) return { ok: false, reason: 'out of reach' };
    const f = forward(thL, thR);
    const r = { ok: true, thL, thR, fk: f };
    return checkPose(r);
  }

  function wrap(a) { while (a > Math.PI) a -= 2 * Math.PI; while (a < -Math.PI) a += 2 * Math.PI; return a; }

  function checkPose(r) {
    const f = r.fk;
    if (!f) return { ok: false, reason: 'links do not close' };
    const lim = (M.MAX_US - M.HOME_US) / M.US_PER_DEG * DEG;   // +-90 deg by default
    const dL = wrap(r.thL - M.HOME_THETA_DEG[0] * DEG), dR = wrap(r.thR - M.HOME_THETA_DEG[1] * DEG);
    if (Math.abs(dL) > lim || Math.abs(dR) > lim) return { ok: false, reason: 'servo out of range', ...r };
    const SL = [-M.BASE_HALF, 0], SR = [M.BASE_HALF, 0];
    const angleAt = (o, a, b) => {
      const u = sub(a, o), v = sub(b, o);
      return Math.acos(Math.max(-1, Math.min(1, (u[0] * v[0] + u[1] * v[1]) / (len(u) * len(v))))) / DEG;
    };
    const elbowL = angleAt(f.EL, SL, f.P), elbowR = angleAt(f.ER, SR, f.P);
    if (elbowL < M.MIN_ELBOW_DEG || elbowL > 180 - M.MIN_ELBOW_DEG ||
        elbowR < M.MIN_ELBOW_DEG || elbowR > 180 - M.MIN_ELBOW_DEG) return { ok: false, reason: 'arm straight (singular)', ...r };
    const head = angleAt(f.P, f.EL, f.ER);
    if (head < M.MIN_HEAD_DEG || head > M.MAX_HEAD_DEG) return { ok: false, reason: 'head angle', ...r };
    // The two elbows must stay outside the servos (left elbow left of the right one).
    if (f.EL[0] > f.ER[0]) return { ok: false, reason: 'elbows crossed', ...r };
    return r;
  }

  // Inverse for the probe tip (arm frame). The tip offset turns with the left
  // distal link, so solve for P by fixed-point iteration; it converges in a few
  // rounds because the offset (~15 mm) is small next to the 140 mm link.
  function inverseTip(T, phiGuess = 22.66 * DEG) {
    let phi = phiGuess, r = null;
    for (let i = 0; i < 12; i++) {
      const P = sub(T, rot(M.TIP_OFFSET, phi));
      r = inverseHead(P);
      if (!r.fk) return r;
      const next = r.fk.phiL;
      if (Math.abs(next - phi) < 1e-7) break;
      phi = next;
    }
    if (r.ok && len(sub(r.fk.tip, T)) > 0.01) return { ok: false, reason: 'tip solve failed' };
    return r;
  }

  // ---------- Servo pulses ----------
  // Pulse for a proximal angle with default calibration (positive = counter-clockwise from above).
  function angleToUs(side, th) {
    return M.HOME_US + wrap(th - M.HOME_THETA_DEG[side] * DEG) / DEG * M.US_PER_DEG;
  }

  // ---------- Machine-frame helpers ----------
  // Full pose of one arm for a tip target in machine coordinates.
  function armPose(arm, tipMachine) {
    const r = inverseTip(toArm(arm, tipMachine));
    if (!r.ok) return r;
    return { ...r, machine: poseToMachine(arm, r.fk), us: [angleToUs(0, r.thL), angleToUs(1, r.thR)] };
  }

  function poseFromAngles(arm, thL, thR) {
    const f = forward(thL, thR);
    return f && poseToMachine(arm, f);
  }

  function poseToMachine(arm, f) {
    const tm = (p) => toMachine(arm, p);
    const SL = tm([-M.BASE_HALF, 0]), SR = tm([M.BASE_HALF, 0]);
    const phi = arm === 0 ? f.phiL : f.phiL + Math.PI;
    const P = tm(f.P);
    const boxes = M.HEAD_POLYS.map((poly) => poly.map((c) => add(P, rot(c, phi))));
    // Bounding circle of each outline, for a quick "too far apart to matter" test.
    const circles = boxes.map((poly) => {
      const c = [poly.reduce((s, q) => s + q[0], 0) / poly.length, poly.reduce((s, q) => s + q[1], 0) / poly.length];
      return { c, r: Math.max(...poly.map((q) => len(sub(q, c)))) };
    });
    return { SL, SR, EL: tm(f.EL), ER: tm(f.ER), P, tip: tm(f.tip), phi, boxes, circles };
  }

  // ---------- Collision ----------
  // Distance between segments ab and cd (0 if they cross). Plain arithmetic: this runs
  // thousands of times per plan, so it allocates nothing.
  function ptSegD(px, py, ax, ay, bx, by) {
    const vx = bx - ax, vy = by - ay, l2 = vx * vx + vy * vy;
    let t = l2 > 0 ? ((px - ax) * vx + (py - ay) * vy) / l2 : 0;
    t = t < 0 ? 0 : t > 1 ? 1 : t;
    const dx = px - (ax + vx * t), dy = py - (ay + vy * t);
    return Math.sqrt(dx * dx + dy * dy);
  }
  function segDist(a, b, c, d) {
    const ax = a[0], ay = a[1], bx = b[0], by = b[1], cx = c[0], cy = c[1], dx = d[0], dy = d[1];
    const d1 = (bx - ax) * (cy - ay) - (by - ay) * (cx - ax), d2 = (bx - ax) * (dy - ay) - (by - ay) * (dx - ax);
    const d3 = (dx - cx) * (ay - cy) - (dy - cy) * (ax - cx), d4 = (dx - cx) * (by - cy) - (dy - cy) * (bx - cx);
    if ((d1 > 0) !== (d2 > 0) && (d3 > 0) !== (d4 > 0)) return 0;
    return Math.min(ptSegD(ax, ay, cx, cy, dx, dy), ptSegD(bx, by, cx, cy, dx, dy), ptSegD(cx, cy, ax, ay, bx, by), ptSegD(dx, dy, ax, ay, bx, by));
  }
  function inPoly(p, poly) {
    let inside = false;
    for (let i = 0, j = poly.length - 1; i < poly.length; j = i++) {
      const [xi, yi] = poly[i], [xj, yj] = poly[j];
      if ((yi > p[1]) !== (yj > p[1]) && p[0] < ((xj - xi) * (p[1] - yi)) / (yj - yi) + xi) inside = !inside;
    }
    return inside;
  }
  function polyDist(A, B) {
    if (inPoly(A[0], B) || inPoly(B[0], A)) return 0;
    let m = Infinity;
    for (let i = 0; i < A.length; i++)
      for (let j = 0; j < B.length; j++)
        m = Math.min(m, segDist(A[i], A[(i + 1) % A.length], B[j], B[(j + 1) % B.length]));
    return m;
  }
  function polySegDist(poly, a, b) {
    if (inPoly(a, poly)) return 0;
    let m = Infinity;
    for (let i = 0; i < poly.length; i++) m = Math.min(m, segDist(poly[i], poly[(i + 1) % poly.length], a, b));
    return m;
  }

  // Smallest gap (mm) between arm A and arm B in machine poses pa, pb. Negative = overlap.
  // Exact polygon distances are only worked out where the bounding circles say the
  // answer could be smaller than the gap found so far.
  function armGap(pa, pb) {
    let gap = Infinity;
    const ptSeg = (p, a, b) => segDist(p, p, a, b);
    const cand = [];
    for (let i = 0; i < pa.boxes.length; i++)
      for (let j = 0; j < pb.boxes.length; j++) {
        const ca = pa.circles[i], cb = pb.circles[j];
        cand.push([len(sub(ca.c, cb.c)) - ca.r - cb.r, i, j]);
      }
    cand.sort((u, v) => u[0] - v[0]);   // nearest first, so the rest are usually skipped
    for (const [lb, i, j] of cand) {
      if (lb >= gap) break;
      gap = Math.min(gap, polyDist(pa.boxes[i], pb.boxes[j]));
    }
    const links = (p) => [[p.EL, p.P], [p.ER, p.P]];
    const polyLink = (pose, a, b) => {
      for (let i = 0; i < pose.boxes.length; i++) {
        const c = pose.circles[i];
        if (ptSeg(c.c, a, b) - c.r - M.LINK_HALF_WIDTH >= gap) continue;
        gap = Math.min(gap, polySegDist(pose.boxes[i], a, b) - M.LINK_HALF_WIDTH);
      }
    };
    for (const [a, b] of links(pb)) polyLink(pa, a, b);
    for (const [a, b] of links(pa)) polyLink(pb, a, b);
    for (const [a, b] of links(pa)) for (const [c, d] of links(pb)) gap = Math.min(gap, segDist(a, b, c, d) - 2 * M.LINK_HALF_WIDTH);
    return gap;
  }

  // Can the two tips sit at ta and tb (machine) at the same time?
  function pairPose(ta, tb) {
    const pa = armPose(0, ta);
    if (!pa.ok) return { ok: false, reason: 'A: ' + pa.reason };
    const pb = armPose(1, tb);
    if (!pb.ok) return { ok: false, reason: 'B: ' + pb.reason };
    const gap = armGap(pa.machine, pb.machine);
    if (gap < M.CLEARANCE) return { ok: false, reason: 'arms collide', gap };
    return { ok: true, a: pa, b: pb, gap };
  }

  // Straight-line move of both tips, in step with each other (as the firmware does it).
  // Checks reach and clearance along the way.
  function checkMove(fromA, fromB, toA, toB, samples = 24) {
    for (let i = 1; i <= samples; i++) {
      const t = i / samples;
      const a = [fromA[0] + (toA[0] - fromA[0]) * t, fromA[1] + (toA[1] - fromA[1]) * t];
      const b = [fromB[0] + (toB[0] - fromB[0]) * t, fromB[1] + (toB[1] - fromB[1]) * t];
      const r = pairPose(a, b);
      if (!r.ok) return { ok: false, reason: r.reason, at: t };
    }
    return { ok: true };
  }

  const HOME_TIP = [forward(M.HOME_THETA_DEG[0] * DEG, M.HOME_THETA_DEG[1] * DEG).tip];
  M.HOME_TIP_A = toMachine(0, HOME_TIP[0]);
  M.HOME_TIP_B = toMachine(1, HOME_TIP[0]);

  G.Geo = {
    M, DEG, forward, inverseHead, inverseTip, armPose, poseFromAngles, poseToMachine,
    toMachine, toArm, armGap, pairPose, checkMove, angleToUs, segDist,
    // Z: depth (mm below fully up) at which the tip touches a board of thickness t.
    contactDepth: (t) => M.TIP_Z_UP - (M.FIXTURE_FLOOR_Z + t),
  };
})(typeof window !== 'undefined' ? window : globalThis);
