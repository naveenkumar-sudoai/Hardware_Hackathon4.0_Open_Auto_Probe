// A demo board shaped like the DUT in the CAD (100 x 80 mm, 9 x 7 grid of test pads on a
// 10 mm pitch), written out as real KiCad-style Gerber X2 + Excellon files so the whole
// pipeline (parser, netlist, planner, simulator) can be tried without a board of your own.
(function (G) {
  function demoBoardFiles() {
    const pads = [];      // {x, y, ap, net, ref, pin, layers: 'both'|'top', func}
    const tracks = { top: [], bottom: [] };   // {pts: [[x,y]...], w, net}
    const vias = [];      // {x, y, net}
    const grid = (i, j) => [10 + 10 * i, 10 + 10 * j];

    // 63 plated through-hole test pads, TP1..TP63.
    for (let j = 0; j < 7; j++)
      for (let i = 0; i < 9; i++) {
        const [x, y] = grid(i, j);
        pads.push({ x, y, ap: 'TH', net: null, ref: 'TP' + (j * 9 + i + 1), pin: '1', layers: 'both', func: 'ComponentPad', i, j });
      }
    const tp = (i, j) => pads[j * 9 + i];
    const route = (layer, net, w, ...pts) => tracks[layer].push({ pts, w, net });

    // GND: column 0, on the top layer. VCC: column 8, on the bottom layer only
    // (so its connections can only be found through the plated holes).
    for (let j = 0; j < 7; j++) { tp(0, j).net = 'GND'; tp(8, j).net = '+3V3'; }
    route('top', 'GND', 1.0, grid(0, 0), grid(0, 6));
    route('bottom', '+3V3', 1.0, grid(8, 0), grid(8, 6));
    // Rows 1-5: pads 1-3 joined (top), pads 5-7 joined (bottom, with a via mid-way).
    for (let j = 1; j <= 5; j++) {
      for (let i = 1; i <= 3; i++) tp(i, j).net = `/SIG${j}_L`;
      for (let i = 5; i <= 7; i++) tp(i, j).net = `/SIG${j}_R`;
      tp(4, j).net = `/MID${j}`;
      route('top', `/SIG${j}_L`, 0.4, grid(1, j), grid(3, j));
      route('bottom', `/SIG${j}_R`, 0.4, grid(5, j), [65, 10 + 10 * j + 3], grid(6, j), grid(7, j));
    }
    // Rows 0 and 6: neighbouring pairs, plus a diagonal.
    for (const j of [0, 6]) {
      for (let i = 1; i <= 7; i += 2) {
        const net = `/PAIR${j}_${i}`;
        tp(i, j).net = net;
        if (i + 1 <= 7) { tp(i + 1, j).net = net; route('top', net, 0.3, grid(i, j), grid(i + 1, j)); }
      }
    }
    // Two 0603-size SMD pads per resistor, 0.7 mm apart, each end wired to a test pad.
    const res = [
      { ref: 'R1', c: [45, 15], a: tp(4, 1), b: tp(4, 0) },
      { ref: 'R2', c: [45, 35], a: tp(4, 3), b: tp(4, 2) },
      { ref: 'R3', c: [45, 55], a: tp(4, 5), b: tp(4, 6) },
    ];
    for (const r of res) {
      // The lower SMD pad goes to the lower test pad, so the two routes never cross.
      const [lo, hi] = r.a.y < r.b.y ? [r.a, r.b] : [r.b, r.a];
      const pa = { x: r.c[0], y: r.c[1] - 0.8, ap: 'SMD', ref: r.ref, pin: '1', layers: 'top', func: 'SMDPad,CuDef', net: lo.net };
      const pb = { x: r.c[0], y: r.c[1] + 0.8, ap: 'SMD', ref: r.ref, pin: '2', layers: 'top', func: 'SMDPad,CuDef', net: hi.net };
      pads.push(pa, pb);
      route('top', pa.net, 0.25, [pa.x, pa.y], [lo.x, lo.y]);
      route('top', pb.net, 0.25, [pb.x, pb.y], [hi.x, hi.y]);
    }
    // A plain via on SIG3_R's bottom route (where the route bends).
    vias.push({ x: 65, y: 43, net: '/SIG3_R' });
    pads.forEach((p) => { if (!p.net) p.net = `/${p.ref}`; });

    // ---------- Writers ----------
    const n6 = (v) => Math.round(v * 1e6);
    const XY = (x, y) => `X${n6(x)}Y${n6(y)}`;
    const head = (fn, extra = '') =>
      `%TF.GenerationSoftware,FlyingProbeDemo,1*%\n%TF.ProjectId,FlyingProbeDemo,0,rev1*%\n%TF.FileFunction,${fn}*%\n%TF.FilePolarity,Positive*%\n%FSLAX46Y46*%\n%MOMM*%\n%LPD*%\nG01*\n` +
      `%AMRoundRect*\n4,1,4,$2,$3,$4,$5,$6,$7,$8,$9,$2,$3,0*\n1,1,$1+$1,$2,$3*\n1,1,$1+$1,$4,$5*\n1,1,$1+$1,$6,$7*\n1,1,$1+$1,$8,$9*\n20,1,$1+$1,$2,$3,$4,$5,0*\n20,1,$1+$1,$4,$5,$6,$7,0*\n20,1,$1+$1,$6,$7,$8,$9,0*\n20,1,$1+$1,$8,$9,$2,$3,0*%\n` + extra;

    function copper(side) {
      const L = side === 'top' ? 'L1,Top' : 'L2,Bot';
      let s = head(`Copper,${L}`);
      s += '%TA.AperFunction,ComponentPad*%\n%ADD10C,1.800000*%\n%TD*%\n';
      s += '%TA.AperFunction,SMDPad,CuDef*%\n%ADD11RoundRect,0.100000X-0.450000X-0.400000X0.450000X-0.400000X0.450000X0.400000X-0.450000X0.400000X0*%\n%TD*%\n';
      s += '%TA.AperFunction,ViaPad*%\n%ADD12C,0.800000*%\n%TD*%\n';
      const widths = [...new Set(tracks.top.concat(tracks.bottom).map((t) => t.w))];
      s += '%TA.AperFunction,Conductor*%\n';
      widths.forEach((w, k) => (s += `%ADD${20 + k}C,${w.toFixed(6)}*%\n`));
      s += '%TD*%\n';
      for (const t of tracks[side]) {
        s += `D${20 + widths.indexOf(t.w)}*\n%TO.N,${t.net}*%\n`;
        s += `${XY(...t.pts[0])}D02*\n`;
        for (const p of t.pts.slice(1)) s += `${XY(...p)}D01*\n`;
        s += '%TD*%\n';
      }
      for (const v of vias) s += `D12*\n%TO.N,${v.net}*%\n${XY(v.x, v.y)}D03*\n%TD*%\n`;
      for (const p of pads) {
        if (side === 'bottom' && p.layers !== 'both') continue;
        s += `D${p.ap === 'TH' ? 10 : 11}*\n%TO.P,${p.ref},${p.pin}*%\n%TO.N,${p.net}*%\n${XY(p.x, p.y)}D03*\n%TD*%\n`;
      }
      return s + 'M02*\n';
    }
    function mask() {
      let s = head('Soldermask,Top', '');
      s += '%ADD10C,1.900000*%\n%ADD11R,1.000000X0.900000*%\n';
      for (const p of pads) s += `D${p.ap === 'TH' ? 10 : 11}*\n${XY(p.x, p.y)}D03*\n`;
      return s + 'M02*\n';
    }
    function outline() {
      let s = head('Profile,NP') + '%TA.AperFunction,Profile*%\n%ADD10C,0.050000*%\n%TD*%\nD10*\n';
      s += `${XY(0, 0)}D02*\n${XY(100, 0)}D01*\n${XY(100, 80)}D01*\n${XY(0, 80)}D01*\n${XY(0, 0)}D01*\n`;
      return s + 'M02*\n';
    }
    function silk() {
      let s = head('Legend,Top') + '%ADD10C,0.150000*%\nD10*\n';
      for (const p of pads) if (p.ap === 'TH') {
        const r = 1.4;
        s += `${XY(p.x + r, p.y)}D02*\nG75*\nG03*\n${XY(p.x + r, p.y)}I${n6(-r)}J0D01*\nG01*\n`;
      }
      for (const r of res) { const [x, y] = r.c; s += `${XY(x - 1, y - 1.6)}D02*\n${XY(x + 1, y - 1.6)}D01*\n${XY(x - 1, y + 1.6)}D02*\n${XY(x + 1, y + 1.6)}D01*\n`; }
      return s + 'M02*\n';
    }
    function drill() {
      let s = 'M48\n; DRILL file {FlyingProbeDemo}\n; #@! TF.FileFunction,Plated,1,2,PTH\nFMAT,2\nMETRIC\nT1C0.800\nT2C0.400\n%\nG90\nG05\nT1\n';
      for (const p of pads) if (p.ap === 'TH') s += `X${p.x.toFixed(3)}Y${p.y.toFixed(3)}\n`;
      s += 'T2\n';
      for (const v of vias) s += `X${v.x.toFixed(3)}Y${v.y.toFixed(3)}\n`;
      return s + 'M30\n';
    }
    return [
      { name: 'FlyingProbeDemo-F_Cu.gbr', text: copper('top') },
      { name: 'FlyingProbeDemo-B_Cu.gbr', text: copper('bottom') },
      { name: 'FlyingProbeDemo-F_Mask.gbr', text: mask() },
      { name: 'FlyingProbeDemo-F_Silkscreen.gbr', text: silk() },
      { name: 'FlyingProbeDemo-Edge_Cuts.gbr', text: outline() },
      { name: 'FlyingProbeDemo-PTH.drl', text: drill() },
    ];
  }

  G.Demo = { demoBoardFiles };
})(typeof window !== 'undefined' ? window : globalThis);
