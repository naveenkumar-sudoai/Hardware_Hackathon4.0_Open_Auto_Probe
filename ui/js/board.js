// Board model built from Gerber/drill files: layers, pads, nets, placement on the
// fixture, and the probe test plan.
(function (G) {
  const { parseGerber, parseExcellon, layerBounds } = G.Gerber;
  const Geo = G.Geo;

  // ---------- Which file is which ----------
  function classify(name, text) {
    const base = name.split(/[\\/]/).pop();
    const n = base.toLowerCase();
    const head = text.slice(0, 400);
    const isGerber = /%FS|%MO|G04|%TF/.test(head);
    if (/^\s*(;.*\n\s*)*M48/.test(head) || (!isGerber && /\.(drl|xln|exc|drd|nc|txt)$/.test(n))) {
      return { kind: 'drill', plated: !/npth|non.?plated/i.test(n) };
    }
    if (!isGerber) return { kind: 'ignore' };
    const ff = /%TF\.FileFunction,([^*]*)\*%/.exec(text);
    if (ff) {
      const f = ff[1].split(',');
      const side = /Top/.test(f[1] + f[2]) ? 'top' : /Bot/.test(f[1] + f[2]) ? 'bottom' : 'inner';
      if (f[0] === 'Copper') return { kind: 'copper', side: f[2] === 'Top' ? 'top' : f[2] === 'Bot' ? 'bottom' : 'inner', order: parseInt(f[1].slice(1), 10) || 0 };
      if (f[0] === 'Soldermask') return { kind: 'mask', side };
      if (f[0] === 'Legend') return { kind: 'silk', side };
      if (f[0] === 'Profile') return { kind: 'profile' };
      if (f[0] === 'Plated') return { kind: 'drillgbr', plated: true };
      if (f[0] === 'NonPlated') return { kind: 'drillgbr', plated: false };
      return { kind: 'ignore' };
    }
    if (/\.gtl$|f[._]cu|\.cmp$|top[._ -]?(copper|layer)/.test(n)) return { kind: 'copper', side: 'top', order: 1 };
    if (/\.gbl$|b[._]cu|\.sol$|bot(tom)?[._ -]?(copper|layer)/.test(n)) return { kind: 'copper', side: 'bottom', order: 99 };
    let m;
    if ((m = /\.g(\d+)$|in(\d+)[._]cu|\.gp(\d+)$/.exec(n))) return { kind: 'copper', side: 'inner', order: 1 + +(m[1] || m[2] || m[3]) };
    if (/\.gts$|f[._]mask|\.stc$|top[._ -]?(solder)?mask/.test(n)) return { kind: 'mask', side: 'top' };
    if (/\.gbs$|b[._]mask|\.sts$|bot(tom)?[._ -]?(solder)?mask/.test(n)) return { kind: 'mask', side: 'bottom' };
    if (/\.gko$|\.gm\d*$|edge[._]cuts|outline|\.gml$|\.oln$|profile/.test(n)) return { kind: 'profile' };
    if (/\.gto$|f[._]silk/.test(n)) return { kind: 'silk', side: 'top' };
    if (/drl|drill/.test(n)) return { kind: 'drillgbr', plated: !/npth/.test(n) };
    return { kind: 'ignore' };
  }

  // ---------- Loading ----------
  // files: [{name, text}]
  function loadBoard(files) {
    const b = { name: '', copper: [], mask: {}, silk: {}, profile: null, holes: [], warnings: [], files: [] };
    for (const f of files) {
      const c = classify(f.name, f.text);
      b.files.push({ name: f.name.split(/[\\/]/).pop(), kind: c.kind, side: c.side });
      if (c.kind === 'ignore') continue;
      if (c.kind === 'drill') {
        b.holes.push(...parseExcellon(f.text, c.plated).holes);
        continue;
      }
      const layer = parseGerber(f.text);
      layer.name = f.name;
      b.warnings.push(...layer.warnings.map((w) => `${f.name}: ${w}`));
      if (c.kind === 'copper') b.copper.push({ ...layer, side: c.side, order: c.order });
      else if (c.kind === 'mask') b.mask[c.side] = layer;
      else if (c.kind === 'silk') b.silk[c.side] = layer;
      else if (c.kind === 'profile') b.profile = layer;
      else if (c.kind === 'drillgbr') {
        for (const o of layer.objects) if (o.t === 'flash') b.holes.push({ x: o.x, y: o.y, d: o.ap.shape.w || 2 * o.ap.shape.r, plated: c.plated });
      }
      if (!b.name && layer.attrs.ProjectId) b.name = layer.attrs.ProjectId.split(',')[0];
    }
    if (!b.copper.length) throw new Error('No copper layer found. Include the top copper Gerber (for example *-F_Cu.gbr or *.gtl).');
    b.copper.sort((p, q) => p.order - q.order);
    // Same hole from a .drl and a drill Gerber: keep one.
    const seen = new Set();
    b.holes = b.holes.filter((h) => { const k = `${h.x.toFixed(2)},${h.y.toFixed(2)}`; if (seen.has(k)) return false; seen.add(k); return true; });

    // Board extent: the outline if there is one, else the copper.
    let bb = [Infinity, Infinity, -Infinity, -Infinity];
    const grow = (q) => (bb = [Math.min(bb[0], q[0]), Math.min(bb[1], q[1]), Math.max(bb[2], q[2]), Math.max(bb[3], q[3])]);
    if (b.profile && b.profile.objects.length) grow(layerBounds(b.profile, true));
    else b.copper.forEach((l) => grow(layerBounds(l)));
    b.bbox = bb;
    b.size = [bb[2] - bb[0], bb[3] - bb[1]];
    if (!b.name) b.name = (files[0]?.name || 'board').split(/[\\/]/).pop().replace(/[-_.][^-_.]*$/, '');

    buildPads(b);
    buildNets(b);
    return b;
  }

  // ---------- Pads ----------
  function buildPads(b) {
    b.pads = [];
    for (const layer of b.copper) {
      if (layer.side === 'inner') continue;
      for (const o of layer.objects) {
        if (o.t !== 'flash' || o.pol !== 'D') continue;
        const f = o.func || '';
        if (/Fiducial|NonConductor|Conductor/.test(f) && !/Pad/.test(f)) continue;
        if (/FiducialPad/.test(f)) continue;
        const s = o.ap.shape;
        b.pads.push({
          x: o.x, y: o.y, side: layer.side,
          w: s.w || 2 * s.r, h: s.h || 2 * s.r, r: s.r,
          net: o.net, pin: o.pin, func: f,
          via: /ViaPad/.test(f),
        });
      }
    }
    // A through-hole pad shows up on both copper layers: keep the top one only.
    const onTop = new Set(b.pads.filter((p) => p.side === 'top').map((p) => `${p.x.toFixed(3)},${p.y.toFixed(3)}`));
    b.pads = b.pads.filter((p) => p.side === 'top' || !onTop.has(`${p.x.toFixed(3)},${p.y.toFixed(3)}`));
    // Exposed through the solder mask? Checked against a raster of the top mask.
    const maskTop = b.mask.top;
    let maskRaster = null;
    if (maskTop) maskRaster = rasterize(maskTop, b.bbox, 0.05);
    for (const p of b.pads) {
      p.exposed = p.side === 'top' && (!maskRaster || maskRaster.at(p.x, p.y));
      p.testable = p.exposed && !p.via;
    }
  }

  // ---------- Nets ----------
  function buildNets(b) {
    const x2 = b.pads.filter((p) => p.net !== undefined).length;
    b.netSource = x2 > b.pads.length / 2 ? 'Gerber net attributes (X2)' : 'copper connectivity';
    if (x2 > b.pads.length / 2) {
      for (const p of b.pads) {
        const n = (p.net || '').trim();
        p.netName = !n || /^N\/C$|^unconnected-|^No_Net$/i.test(n) ? null : n;
      }
    } else {
      connectivityNets(b);
    }
    b.nets = new Map();
    b.pads.forEach((p, i) => {
      if (!p.netName) return;
      if (!b.nets.has(p.netName)) b.nets.set(p.netName, []);
      b.nets.get(p.netName).push(i);
    });
  }

  // Nets from the copper itself: rasterise every copper layer, find the connected
  // islands, and join islands on different layers through plated holes.
  function connectivityNets(b) {
    const res = Math.max(0.025, Math.max(b.size[0], b.size[1]) / 3000);
    const layers = b.copper.map((l) => ({ l, r: rasterize(l, b.bbox, res) }));
    const base = [];
    let total = 0;
    for (const L of layers) {
      L.labels = labelIslands(L.r);
      base.push(total);
      total += L.labels.count + 1;
    }
    const parent = new Int32Array(total).map((_, i) => i);
    const find = (i) => { while (parent[i] !== i) i = parent[i] = parent[parent[i]]; return i; };
    const union = (i, j) => { i = find(i); j = find(j); if (i !== j) parent[i] = j; };
    for (const h of b.holes) {
      if (!h.plated) continue;
      let prev = -1;
      layers.forEach((L, k) => {
        const id = L.labels.near(h.x, h.y, h.d / 2 + 2 * res);
        if (id > 0) { const g = base[k] + id; if (prev >= 0) union(prev, g); prev = g; }
      });
    }
    const names = new Map();
    for (const p of b.pads) {
      const k = b.copper.findIndex((l) => l.side === p.side);
      const id = layers[k].labels.near(p.x, p.y, 0);
      if (id <= 0) { p.netName = null; continue; }
      const root = find(base[k] + id);
      if (!names.has(root)) names.set(root, 'N' + (names.size + 1));
      p.netName = names.get(root);
    }
  }

  function rasterize(layer, bbox, res) {
    const pad = 2;
    const W = Math.ceil((bbox[2] - bbox[0]) / res) + 2 * pad, H = Math.ceil((bbox[3] - bbox[1]) / res) + 2 * pad;
    const cv = new OffscreenCanvas(W, H);
    const ctx = cv.getContext('2d', { willReadFrequently: true });
    ctx.setTransform(1 / res, 0, 0, -1 / res, pad - bbox[0] / res, pad + bbox[3] / res);
    G.Gerber.drawLayer(ctx, layer, '#fff', { minWidth: res });
    const img = ctx.getImageData(0, 0, W, H).data;
    const bits = new Uint8Array(W * H);
    for (let i = 0; i < W * H; i++) bits[i] = img[i * 4 + 3] > 127 && img[i * 4] > 127 ? 1 : 0;
    const px = (x, y) => [Math.floor(pad + (x - bbox[0]) / res), Math.floor(pad + (bbox[3] - y) / res)];
    return {
      W, H, bits, res, px,
      at(x, y) { const [i, j] = px(x, y); return i >= 0 && j >= 0 && i < W && j < H && bits[j * W + i] === 1; },
    };
  }

  function labelIslands(r) {
    const { W, H, bits } = r;
    const lab = new Int32Array(W * H);
    let count = 0;
    const stack = new Int32Array(W * H);
    for (let s = 0; s < W * H; s++) {
      if (!bits[s] || lab[s]) continue;
      count++;
      let top = 0;
      stack[top++] = s;
      lab[s] = count;
      while (top) {
        const i = stack[--top], x = i % W;
        const nb = [x > 0 ? i - 1 : -1, x < W - 1 ? i + 1 : -1, i - W, i + W];
        for (const j of nb) if (j >= 0 && j < W * H && bits[j] && !lab[j]) { lab[j] = count; stack[top++] = j; }
      }
    }
    return {
      count,
      // Island at (x, y), or the nearest within radius (a drilled pad's ring).
      near(x, y, radius) {
        const [i, j] = r.px(x, y);
        const get = (a, b2) => (a >= 0 && b2 >= 0 && a < W && b2 < H ? lab[b2 * W + a] : 0);
        if (get(i, j)) return get(i, j);
        const n = Math.ceil(radius / r.res);
        for (let d = 1; d <= n; d++)
          for (let k = 0; k < 16; k++) {
            const a = (k / 16) * 2 * Math.PI, v = get(Math.round(i + d * Math.cos(a)), Math.round(j + d * Math.sin(a)));
            if (v) return v;
          }
        return 0;
      },
    };
  }

  // ---------- Placement on the fixture ----------
  // The board's outline box, turned by rot degrees, has its lower-left corner at
  // the fence datum plus offset. Returns board-mm -> machine-mm.
  function placement(b, rot, off) {
    const a = (rot * Math.PI) / 180, c = Math.round(Math.cos(a) * 1e9) / 1e9, s = Math.round(Math.sin(a) * 1e9) / 1e9;
    const corners = [[b.bbox[0], b.bbox[1]], [b.bbox[2], b.bbox[1]], [b.bbox[2], b.bbox[3]], [b.bbox[0], b.bbox[3]]].map(([x, y]) => [x * c - y * s, x * s + y * c]);
    const minU = Math.min(...corners.map((q) => q[0])), minV = Math.min(...corners.map((q) => q[1]));
    const maxU = Math.max(...corners.map((q) => q[0])), maxV = Math.max(...corners.map((q) => q[1]));
    const tx = Geo.M.DATUM[0] + off[0] - minU, ty = Geo.M.DATUM[1] + off[1] - minV;
    const size = [maxU - minU, maxV - minV];
    return {
      rot, off, size, matrix: [c, s, -s, c, tx, ty],
      toMachine: (x, y) => [x * c - y * s + tx, x * s + y * c + ty],
      toBoard: (x, y) => [(x - tx) * c + (y - ty) * s, -(x - tx) * s + (y - ty) * c],
      fits: size[0] <= Geo.M.POCKET[0] + 0.01 && size[1] <= Geo.M.POCKET[1] + 0.01,
    };
  }

  // ---------- Test plan ----------
  const dist = (a, b) => Math.hypot(a[0] - b[0], a[1] - b[1]);

  function buildPlan(b, place, o) {
    const t0 = performance.now();
    const pads = b.pads;
    const M = pads.map((p) => place.toMachine(p.x, p.y));
    const reachA = [], reachB = [];
    pads.forEach((p, i) => {
      if (!p.testable) return;
      const a = Geo.armPose(0, M[i]), bb = Geo.armPose(1, M[i]);
      reachA[i] = a.ok ? a.machine : null;
      reachB[i] = bb.ok ? bb.machine : null;
    });
    Geo.M.CLEARANCE = o.clearance;
    // Where on a pad a tip may land: the centre, or off-centre inside the pad (keeping
    // o.padMargin from its edge), which can buy clearance between the heads.
    const spots = pads.map((p, i) => {
      if (!p.testable) return [];
      const hw = Math.max(0, p.w / 2 - o.padMargin), hh = Math.max(0, p.h / 2 - o.padMargin);
      const list = [M[i]];
      if (hw > 0.05 && hh > 0.05)
        for (let k = 0; k < 8; k++) {
          const a = (k * Math.PI) / 4;
          list.push(place.toMachine(p.x + hw * Math.cos(a), p.y + hh * Math.sin(a)));
        }
      return list;
    });
    const poseCache = [new Map(), new Map()];
    const poseAt = (arm, pt) => {
      const k = pt[0].toFixed(3) + ',' + pt[1].toFixed(3);
      if (!poseCache[arm].has(k)) { const r = Geo.armPose(arm, pt); poseCache[arm].set(k, r.ok ? r.machine : null); }
      return poseCache[arm].get(k);
    };
    // Probe assignment for a pad pair: which pad gets probe A and where on each pad the
    // tips land; null if no way works. Centres first, then the off-centre spot pair
    // with the most room between the heads.
    const pairCache = new Map();
    function assign(p, q) {
      const key = p < q ? p * 100003 + q : q * 100003 + p;
      if (pairCache.has(key)) return pairCache.get(key);
      let r = null;
      // Prefer the pad nearer arm A (lower y) for probe A: it keeps the arms apart.
      const [lo, hi] = M[p][1] <= M[q][1] ? [p, q] : [q, p];
      let centreGap = -Infinity;
      for (const [i, j] of [[lo, hi], [hi, lo]]) {
        if (!reachA[i] || !reachB[j]) continue;
        const g = Geo.armGap(reachA[i], reachB[j]);
        centreGap = Math.max(centreGap, g);
        if (g >= o.clearance) { r = { a: i, b: j, ta: M[i], tb: M[j] }; break; }
      }
      // Moving the tips by at most `reach` each cannot open the gap by much more than
      // twice that, so hopeless pairs skip the off-centre search.
      const reach = Math.max(pads[p].w, pads[p].h, pads[q].w, pads[q].h) / 2;
      if (!r && centreGap > -Infinity && centreGap < o.clearance - 3 * reach - 0.5) { pairCache.set(key, null); return null; }
      if (!r) {
        let bestGap = o.clearance;
        for (const [i, j] of [[lo, hi], [hi, lo]])
          for (const sa of spots[i]) {
            const pa = poseAt(0, sa);
            if (!pa) continue;
            for (const sb of spots[j]) {
              const pb = poseAt(1, sb);
              if (!pb) continue;
              const g = Geo.armGap(pa, pb);
              if (g >= bestGap) { bestGap = g; r = { a: i, b: j, ta: sa, tb: sb, offCentre: true }; }
            }
          }
      }
      pairCache.set(key, r);
      return r;
    }

    const tests = [];
    const report = { unreachablePads: [], untestableNets: [], partialNets: [], isoSkipped: 0, netsChecked: 0 };
    pads.forEach((p, i) => { if (p.testable && !reachA[i] && !reachB[i]) report.unreachablePads.push(i); });

    // Continuity: a shortest spanning tree over each net's probe-able pads,
    // using only pad pairs both probes can reach at once.
    if (o.continuity) {
      for (const [net, idx] of b.nets) {
        const tp = idx.filter((i) => pads[i].testable && (reachA[i] || reachB[i]));
        if (idx.length < 2) continue;
        if (tp.length < 2) { report.untestableNets.push(net); continue; }
        report.netsChecked++;
        const inTree = new Set([tp[0]]);
        const best = new Map();
        const relax = (from) => {
          for (const j of tp) {
            if (inTree.has(j)) continue;
            const d = dist(M[from], M[j]);
            const cur = best.get(j);
            if ((!cur || d < cur.d) && assign(from, j)) best.set(j, { d, from });
          }
        };
        relax(tp[0]);
        while (inTree.size < tp.length) {
          let pick = null;
          for (const [j, e] of best) if (!pick || e.d < pick.e.d) pick = { j, e };
          if (!pick) break;
          best.delete(pick.j);
          inTree.add(pick.j);
          const as = assign(pick.e.from, pick.j);
          tests.push({ kind: 'cont', net, netB: net, pa: as.a, pb: as.b, a: as.ta, b: as.tb, offCentre: as.offCentre });
          relax(pick.j);
        }
        if (inTree.size < tp.length) report.partialNets.push(net);
      }
    }

    // Isolation: each pair of nets whose copper pads come within isoGap of each other.
    if (o.isolation) {
      const cell = 5, grid = new Map();
      const key = (x, y) => `${Math.floor(x / cell)},${Math.floor(y / cell)}`;
      pads.forEach((p, i) => {
        if (!p.netName || p.side !== 'top') return;
        const k = key(p.x, p.y);
        if (!grid.has(k)) grid.set(k, []);
        grid.get(k).push(i);
      });
      const pairs = new Map();
      pads.forEach((p, i) => {
        if (!p.netName || p.side !== 'top') return;
        const cx = Math.floor(p.x / cell), cy = Math.floor(p.y / cell);
        for (let dx = -1; dx <= 1; dx++) for (let dy = -1; dy <= 1; dy++) {
          for (const j of grid.get(`${cx + dx},${cy + dy}`) || []) {
            const q = pads[j];
            if (j <= i || q.netName === p.netName) continue;
            const gap = Math.max(Math.abs(p.x - q.x) - (p.w + q.w) / 2, Math.abs(p.y - q.y) - (p.h + q.h) / 2);
            if (gap <= o.isoGap) {
              const k2 = p.netName < q.netName ? `${p.netName}\u0000${q.netName}` : `${q.netName}\u0000${p.netName}`;
              pairs.set(k2, [p.netName, q.netName]);
            }
          }
        }
      });
      for (const [n1, n2] of pairs.values()) {
        const A = b.nets.get(n1).filter((i) => pads[i].testable), B = b.nets.get(n2).filter((i) => pads[i].testable);
        const cands = [];
        for (const i of A) for (const j of B) cands.push([dist(M[i], M[j]), i, j]);
        cands.sort((u, v) => u[0] - v[0]);
        let found = null;
        for (let k = 0; k < cands.length && k < 600 && !found; k++) found = assign(cands[k][1], cands[k][2]);
        if (found) tests.push({ kind: 'iso', net: pads[found.a].netName, netB: pads[found.b].netName, pa: found.a, pb: found.b, a: found.ta, b: found.tb, offCentre: found.offCentre });
        else report.isoSkipped++;
      }
    }

    // Order: nearest next test from wherever the probes are.
    let curA = Geo.M.HOME_TIP_A, curB = Geo.M.HOME_TIP_B;
    const left = tests.slice(), ordered = [];
    while (left.length) {
      let bi = 0, bd = Infinity;
      for (let k = 0; k < left.length; k++) {
        const t = left[k], d = Math.max(dist(curA, t.a), dist(curB, t.b));
        if (d < bd) { bd = d; bi = k; }
      }
      const t = left.splice(bi, 1)[0];
      ordered.push(t);
      curA = t.a; curB = t.b;
    }

    // Moves between tests, with detours where the straight path would hit.
    curA = Geo.M.HOME_TIP_A; curB = Geo.M.HOME_TIP_B;
    const final = [];
    let seconds = 0;
    const contact = Geo.contactDepth(o.thickness) + o.overtravel, travel = Math.max(0, Geo.contactDepth(o.thickness) - o.lift);
    const zTime = (d) => (d * Geo.M.HALF_STEPS_PER_MM * 1.5) / 1000;
    seconds += zTime(travel);
    for (const t of ordered) {
      const path = planMoves(curA, curB, t.a, t.b);
      if (!path) { report.isoSkipped += t.kind === 'iso' ? 1 : 0; t.skipped = 'no collision-free path'; }
      t.path = path || [];
      for (const w of t.path) { seconds += (1.5 * Math.max(dist(curA, w[0]), dist(curB, w[1]))) / o.speed; curA = w[0]; curB = w[1]; }
      seconds += 2 * zTime(contact - travel) + 0.1;
      final.push(t);
    }
    report.seconds = seconds + zTime(travel);
    report.ms = performance.now() - t0;
    return { tests: final.filter((t) => !t.skipped), report, contact, travel, M };
  }

  // Waypoints [[tipA, tipB], ...] from the current tips to the target, each one a
  // straight in-step move the firmware will accept, or null if no route was found.
  function planMoves(fa, fb, ta, tb) {
    const HA = Geo.M.HOME_TIP_A, HB = Geo.M.HOME_TIP_B;
    const ok = (seq) => {
      let a = fa, b = fb;
      for (const [na, nb] of seq) {
        const n = Math.max(8, Math.ceil(Math.max(dist(a, na), dist(b, nb)) / 2));
        if (!Geo.checkMove(a, b, na, nb, n).ok) return false;
        a = na; b = nb;
      }
      return true;
    };
    const options = [
      [[ta, tb]],
      [[ta, fb], [ta, tb]],
      [[fa, tb], [ta, tb]],
      [[HA, HB], [ta, tb]],
      [[HA, fb], [HA, HB], [ta, HB], [ta, tb]],
      [[fa, HB], [HA, HB], [HA, tb], [ta, tb]],
      [[HA, HB], [ta, HB], [ta, tb]],
      [[HA, HB], [HA, tb], [ta, tb]],
    ];
    for (const seq of options) if (ok(seq)) return seq;
    return null;
  }

  G.Board = { loadBoard, placement, buildPlan, planMoves, classify };
})(typeof window !== 'undefined' ? window : globalThis);
