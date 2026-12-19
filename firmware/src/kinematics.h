#pragma once
// Five-bar arm kinematics and the arm-to-arm collision check.
// Same numbers and maths as ui/js/geometry.js (taken from the CAD): change both together.
//
// Machine frame (mm, from above): origin midway between arm A's servos, +y towards arm B.
// Arm frame: origin midway between that arm's servos, +y towards the board.
// Arm B is arm A turned 180 deg about (0, 150).
#include <math.h>

namespace kin {

constexpr float BASE_HALF = 50.0f;
constexpr float L1 = 100.0f;          // proximal links
constexpr float L2 = 140.0f;          // distal links
constexpr float ARM_B_Y = 300.0f;
constexpr float DEG = (float)M_PI / 180.0f;
constexpr float HOME_THETA[2] = {142.3657f * DEG, 37.6343f * DEG};   // CAD pose, left / right
constexpr float TIP_OFF_X = 9.003f;   // probe tip from the head pivot, in the left distal link's frame
constexpr float TIP_OFF_Y = 11.467f;
constexpr float MIN_ELBOW = 10.0f * DEG;
constexpr float MIN_HEAD = 25.0f * DEG;
constexpr float MAX_HEAD = 155.0f * DEG;
constexpr float LINK_HALF_WIDTH = 7.0f;
// Head part outlines seen from above (convex, from CAD via tools/head_hulls.py), in the
// left distal link's frame: carriage, stepper, Z slider, probe holder.
constexpr int HEAD_POLY_COUNT = 4;
constexpr int HEAD_POLY_MAX = 16;
constexpr int HEAD_POLY_N[HEAD_POLY_COUNT] = {16, 8, 8, 6};
constexpr float HEAD_POLYS[HEAD_POLY_COUNT][HEAD_POLY_MAX][2] = {
    {{-53.0f, 6.0f}, {-42.0f, -11.0f}, {0.0f, -11.0f}, {2.18f, -10.78f}, {6.2f, -9.09f}, {8.25f, -7.28f}, {10.24f, -4.02f}, {10.91f, -1.37f}, {10.91f, 1.37f}, {10.24f, 4.02f}, {8.25f, 7.28f}, {6.2f, 9.09f}, {2.18f, 10.78f}, {0.0f, 11.0f}, {-42.0f, 11.0f}, {-53.0f, 9.0f}},
    {{-52.25f, 9.0f}, {-38.24f, -3.0f}, {-24.26f, -3.0f}, {-10.25f, 9.0f}, {-10.25f, 9.8f}, {-17.25f, 28.0f}, {-45.25f, 28.0f}, {-52.25f, 9.8f}},
    {{-26.25f, -3.0f}, {-24.0f, -5.0f}, {-8.3f, -9.0f}, {4.5f, -9.0f}, {4.5f, 9.0f}, {-8.3f, 9.0f}, {-24.0f, 5.0f}, {-26.25f, 3.0f}},
    {{-6.9f, -5.0f}, {4.5f, -5.0f}, {13.0f, -0.3f}, {13.0f, 12.05f}, {4.9f, 12.05f}, {-6.9f, 5.0f}},
};

struct V2 {
  float x, y;
};
inline V2 operator+(V2 a, V2 b) { return {a.x + b.x, a.y + b.y}; }
inline V2 operator-(V2 a, V2 b) { return {a.x - b.x, a.y - b.y}; }
inline V2 operator*(V2 a, float s) { return {a.x * s, a.y * s}; }
inline float len(V2 v) { return sqrtf(v.x * v.x + v.y * v.y); }
inline V2 rot(V2 v, float a) {
  const float c = cosf(a), s = sinf(a);
  return {v.x * c - v.y * s, v.x * s + v.y * c};
}
inline float wrap(float a) {
  while (a > (float)M_PI) a -= 2 * (float)M_PI;
  while (a < -(float)M_PI) a += 2 * (float)M_PI;
  return a;
}

// Arm frame <-> machine frame (its own inverse).
inline V2 toMachine(int arm, V2 p) { return arm == 0 ? p : V2{-p.x, ARM_B_Y - p.y}; }

struct Pose {
  bool ok;
  const char *reason;
  float thL, thR;      // proximal angles, arm frame, radians
  V2 EL, ER, P, tip;   // arm frame
  float phiL;          // left distal link angle, arm frame
};

// Proximal angles -> pose.
inline Pose forward(float thL, float thR) {
  Pose r{};
  r.thL = thL;
  r.thR = thR;
  r.EL = V2{-BASE_HALF, 0} + V2{L1 * cosf(thL), L1 * sinf(thL)};
  r.ER = V2{BASE_HALF, 0} + V2{L1 * cosf(thR), L1 * sinf(thR)};
  const V2 d = r.ER - r.EL;
  const float dl = len(d);
  if (dl > 2 * L2 || dl < 1e-4f) {
    r.ok = false;
    r.reason = "links do not close";
    return r;
  }
  const float h = sqrtf(L2 * L2 - dl * dl / 4);
  r.P = r.EL + d * 0.5f + V2{-d.y / dl * h, d.x / dl * h};
  r.phiL = atan2f(r.P.y - r.EL.y, r.P.x - r.EL.x);
  r.tip = r.P + rot(V2{TIP_OFF_X, TIP_OFF_Y}, r.phiL);
  r.ok = true;
  r.reason = "";
  return r;
}

inline float angleAt(V2 o, V2 a, V2 b) {
  const V2 u = a - o, v = b - o;
  float c = (u.x * v.x + u.y * v.y) / (len(u) * len(v));
  c = c > 1 ? 1 : (c < -1 ? -1 : c);
  return acosf(c);
}

// Range limits. maxSwing: how far each servo may turn from its home angle.
inline Pose check(Pose r, float maxSwing) {
  if (!r.ok) return r;
  if (fabsf(wrap(r.thL - HOME_THETA[0])) > maxSwing || fabsf(wrap(r.thR - HOME_THETA[1])) > maxSwing) {
    r.ok = false;
    r.reason = "servo out of range";
    return r;
  }
  const float eL = angleAt(r.EL, V2{-BASE_HALF, 0}, r.P), eR = angleAt(r.ER, V2{BASE_HALF, 0}, r.P);
  if (eL < MIN_ELBOW || eL > (float)M_PI - MIN_ELBOW || eR < MIN_ELBOW || eR > (float)M_PI - MIN_ELBOW) {
    r.ok = false;
    r.reason = "arm straight (singular)";
    return r;
  }
  const float head = angleAt(r.P, r.EL, r.ER);
  if (head < MIN_HEAD || head > MAX_HEAD) {
    r.ok = false;
    r.reason = "head angle";
    return r;
  }
  if (r.EL.x > r.ER.x) {
    r.ok = false;
    r.reason = "elbows crossed";
  }
  return r;
}

// Head pivot (arm frame) -> pose.
inline Pose inverseHead(V2 P, float maxSwing) {
  auto side = [&](V2 S, float sign, bool &ok) {
    const V2 v = P - S;
    const float d = len(v);
    const float c = (L1 * L1 + d * d - L2 * L2) / (2 * L1 * d);
    ok = c > -1 && c < 1;
    return ok ? atan2f(v.y, v.x) + sign * acosf(c) : 0.0f;
  };
  bool okL, okR;
  const float thL = side(V2{-BASE_HALF, 0}, +1, okL);
  const float thR = side(V2{BASE_HALF, 0}, -1, okR);
  if (!okL || !okR) {
    Pose r{};
    r.ok = false;
    r.reason = "out of reach";
    return r;
  }
  return check(forward(thL, thR), maxSwing);
}

// Probe tip (arm frame) -> pose. The tip offset turns with the left distal link,
// so P is found by fixed-point iteration.
inline Pose inverseTip(V2 T, float maxSwing) {
  float phi = 22.66f * DEG;
  Pose r{};
  for (int i = 0; i < 12; i++) {
    r = inverseHead(T - rot(V2{TIP_OFF_X, TIP_OFF_Y}, phi), maxSwing);
    if (r.reason[0] == 'o' || r.reason[0] == 'l') return r;   // out of reach / links do not close
    if (fabsf(r.phiL - phi) < 1e-6f) break;
    phi = r.phiL;
  }
  if (r.ok && len(r.tip - T) > 0.05f) {
    r.ok = false;
    r.reason = "tip solve failed";
  }
  return r;
}

// ---------- Collision (machine frame) ----------
struct Poly {
  int n;
  V2 p[HEAD_POLY_MAX];
};
struct Shape {
  Poly poly[HEAD_POLY_COUNT];
  V2 EL, ER, P;
};

inline Shape shapeOf(int arm, const Pose &p) {
  Shape s;
  const float phi = arm == 0 ? p.phiL : p.phiL + (float)M_PI;
  s.P = toMachine(arm, p.P);
  s.EL = toMachine(arm, p.EL);
  s.ER = toMachine(arm, p.ER);
  for (int b = 0; b < HEAD_POLY_COUNT; b++) {
    s.poly[b].n = HEAD_POLY_N[b];
    for (int k = 0; k < HEAD_POLY_N[b]; k++)
      s.poly[b].p[k] = s.P + rot(V2{HEAD_POLYS[b][k][0], HEAD_POLYS[b][k][1]}, phi);
  }
  return s;
}

inline float cross(V2 o, V2 a, V2 b) { return (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x); }
inline float pointSeg(V2 p, V2 a, V2 b) {
  const V2 v = b - a;
  float t = ((p.x - a.x) * v.x + (p.y - a.y) * v.y) / (v.x * v.x + v.y * v.y + 1e-9f);
  t = t < 0 ? 0 : (t > 1 ? 1 : t);
  return len(p - (a + v * t));
}
inline float segDist(V2 a, V2 b, V2 c, V2 d) {
  const float d1 = cross(a, b, c), d2 = cross(a, b, d), d3 = cross(c, d, a), d4 = cross(c, d, b);
  if (((d1 > 0) != (d2 > 0)) && ((d3 > 0) != (d4 > 0))) return 0;
  return fminf(fminf(pointSeg(a, c, d), pointSeg(b, c, d)), fminf(pointSeg(c, a, b), pointSeg(d, a, b)));
}
inline bool inPoly(V2 p, const Poly &q) {
  bool in = false;
  for (int i = 0, j = q.n - 1; i < q.n; j = i++) {
    if ((q.p[i].y > p.y) != (q.p[j].y > p.y) &&
        p.x < (q.p[j].x - q.p[i].x) * (p.y - q.p[i].y) / (q.p[j].y - q.p[i].y) + q.p[i].x)
      in = !in;
  }
  return in;
}
inline float polySeg(const Poly &q, V2 a, V2 b) {
  if (inPoly(a, q)) return 0;
  float m = 1e9f;
  for (int i = 0; i < q.n; i++) m = fminf(m, segDist(q.p[i], q.p[(i + 1) % q.n], a, b));
  return m;
}
inline float polyPoly(const Poly &a, const Poly &b) {
  if (inPoly(a.p[0], b) || inPoly(b.p[0], a)) return 0;
  float m = 1e9f;
  for (int i = 0; i < a.n; i++) m = fminf(m, polySeg(b, a.p[i], a.p[(i + 1) % a.n]));
  return m;
}

// Smallest gap between the two arms (mm). Negative or zero means they touch.
inline float armGap(const Shape &a, const Shape &b) {
  float g = 1e9f;
  for (int i = 0; i < HEAD_POLY_COUNT; i++)
    for (int j = 0; j < HEAD_POLY_COUNT; j++) g = fminf(g, polyPoly(a.poly[i], b.poly[j]));
  const V2 la[2][2] = {{a.EL, a.P}, {a.ER, a.P}}, lb[2][2] = {{b.EL, b.P}, {b.ER, b.P}};
  for (int k = 0; k < 2; k++)
    for (int i = 0; i < HEAD_POLY_COUNT; i++) {
      g = fminf(g, polySeg(a.poly[i], lb[k][0], lb[k][1]) - LINK_HALF_WIDTH);
      g = fminf(g, polySeg(b.poly[i], la[k][0], la[k][1]) - LINK_HALF_WIDTH);
    }
  for (int i = 0; i < 2; i++)
    for (int j = 0; j < 2; j++) g = fminf(g, segDist(la[i][0], la[i][1], lb[j][0], lb[j][1]) - 2 * LINK_HALF_WIDTH);
  return g;
}

}  // namespace kin
