// Gerber (RS-274X with X2 attributes) and Excellon drill parsing, and drawing onto a canvas.
// Coordinates come out in mm, Gerber orientation (y up).
(function (G) {
  // ---------- Expressions in aperture macros ----------
  function evalExpr(src, vars) {
    const s = src.replace(/\$(\d+)/g, (_, n) => `(${vars[+n] ?? 0})`).replace(/[xX]/g, '*').replace(/\s+/g, '');
    let i = 0;
    const num = () => {
      if (s[i] === '(') { i++; const v = sum(); i++; return v; }
      if (s[i] === '-') { i++; return -num(); }
      if (s[i] === '+') { i++; return num(); }
      const m = /^[0-9]*\.?[0-9]+(?:[eE][-+]?[0-9]+)?/.exec(s.slice(i));
      if (!m) throw new Error('bad macro expression: ' + src);
      i += m[0].length;
      return parseFloat(m[0]);
    };
    const prod = () => { let v = num(); while (s[i] === '*' || s[i] === '/') { const op = s[i++]; const r = num(); v = op === '*' ? v * r : v / r; } return v; };
    const sum = () => { let v = prod(); while (s[i] === '+' || s[i] === '-') { const op = s[i++]; const r = prod(); v = op === '+' ? v + r : v - r; } return v; };
    return sum();
  }

  // ---------- Aperture shapes as Path2D (aperture-local mm) ----------
  const rotPt = (x, y, deg) => {
    const a = (deg * Math.PI) / 180, c = Math.cos(a), s = Math.sin(a);
    return [x * c - y * s, x * s + y * c];
  };
  function polyPath(path, pts) {
    pts.forEach(([x, y], k) => (k ? path.lineTo(x, y) : path.moveTo(x, y)));
    path.closePath();
  }
  function rectPts(cx, cy, w, h, deg) {
    return [[-w / 2, -h / 2], [w / 2, -h / 2], [w / 2, h / 2], [-w / 2, h / 2]].map(([x, y]) => rotPt(x + cx, y + cy, deg));
  }

  function macroShape(body, params, scale) {
    const vars = [];
    params.forEach((v, k) => (vars[k + 1] = v));
    // One Path2D per primitive: they overlap with mixed windings, so filling them
    // as a single path would cut holes where they overlap.
    const paths = [];
    let path;
    let r = 0;   // bounding radius, for pad size
    for (const block of body) {
      if (!block || block[0] === '0') continue;
      const asg = /^\$(\d+)=(.*)$/.exec(block);
      if (asg) { vars[+asg[1]] = evalExpr(asg[2], vars); continue; }
      const f = block.split(',').map((t) => evalExpr(t, vars));
      const code = f[0];
      const on = f[1] !== 0;   // exposure-off parts are skipped: rare in copper
      if (!on) continue;
      const sc = (v) => v * scale;
      let pts = null;
      path = new Path2D();
      paths.push(path);
      if (code === 1) {
        const [cx, cy] = rotPt(sc(f[3]), sc(f[4]), f[5] || 0);
        path.moveTo(cx + sc(f[2]) / 2, cy);
        path.arc(cx, cy, sc(f[2]) / 2, 0, 2 * Math.PI);
        r = Math.max(r, Math.hypot(cx, cy) + sc(f[2]) / 2);
      } else if (code === 20 || code === 2) {
        const [w, x1, y1, x2, y2, rot] = [sc(f[2]), sc(f[3]), sc(f[4]), sc(f[5]), sc(f[6]), f[7] || 0];
        const L = Math.hypot(x2 - x1, y2 - y1) || 1e-9, nx = (-(y2 - y1) / L) * w / 2, ny = ((x2 - x1) / L) * w / 2;
        pts = [[x1 + nx, y1 + ny], [x2 + nx, y2 + ny], [x2 - nx, y2 - ny], [x1 - nx, y1 - ny]].map(([x, y]) => rotPt(x, y, rot));
      } else if (code === 21) {
        pts = rectPts(sc(f[4]), sc(f[5]), sc(f[2]), sc(f[3]), 0).map(([x, y]) => rotPt(x, y, f[6] || 0));
      } else if (code === 22) {
        pts = rectPts(sc(f[4]) + sc(f[2]) / 2, sc(f[5]) + sc(f[3]) / 2, sc(f[2]), sc(f[3]), 0).map(([x, y]) => rotPt(x, y, f[6] || 0));
      } else if (code === 4) {
        const n = f[2];
        pts = [];
        for (let k = 0; k <= n; k++) pts.push(rotPt(sc(f[3 + 2 * k]), sc(f[4 + 2 * k]), f[5 + 2 * n] || 0));
      } else if (code === 5) {
        const n = f[2], [cx, cy] = [sc(f[3]), sc(f[4])], rad = sc(f[5]) / 2, rot = f[6] || 0;
        pts = [];
        for (let k = 0; k < n; k++) pts.push(rotPt(cx + rad * Math.cos((2 * Math.PI * k) / n), cy + rad * Math.sin((2 * Math.PI * k) / n), rot));
      } else if (code === 7) {   // thermal: drawn as a full ring
        const [cx, cy] = rotPt(sc(f[1]), sc(f[2]), f[6] || 0), ro = sc(f[3]) / 2, ri = sc(f[4]) / 2;
        path.moveTo(cx + ro, cy); path.arc(cx, cy, ro, 0, 2 * Math.PI);
        path.moveTo(cx + ri, cy); path.arc(cx, cy, ri, 2 * Math.PI, 0, true);
        r = Math.max(r, Math.hypot(cx, cy) + ro);
      }
      if (pts) {
        polyPath(path, pts);
        for (const [x, y] of pts) r = Math.max(r, Math.hypot(x, y));
      }
    }
    return { paths, r };
  }

  function standardShape(type, p) {
    const path = new Path2D();
    let r = 0, w = 0, h = 0;
    if (type === 'C') {
      w = h = p[0]; r = p[0] / 2;
      path.arc(0, 0, r, 0, 2 * Math.PI);
    } else if (type === 'R') {
      w = p[0]; h = p[1]; r = Math.hypot(w, h) / 2;
      path.rect(-w / 2, -h / 2, w, h);
    } else if (type === 'O') {
      w = p[0]; h = p[1]; r = Math.max(w, h) / 2;
      const rr = Math.min(w, h) / 2;
      if (w > h) {
        path.moveTo(-w / 2 + rr, -rr); path.lineTo(w / 2 - rr, -rr); path.arc(w / 2 - rr, 0, rr, -Math.PI / 2, Math.PI / 2);
        path.lineTo(-w / 2 + rr, rr); path.arc(-w / 2 + rr, 0, rr, Math.PI / 2, (3 * Math.PI) / 2);
      } else {
        path.moveTo(rr, -h / 2 + rr); path.lineTo(rr, h / 2 - rr); path.arc(0, h / 2 - rr, rr, 0, Math.PI);
        path.lineTo(-rr, -h / 2 + rr); path.arc(0, -h / 2 + rr, rr, Math.PI, 2 * Math.PI);
      }
      path.closePath();
    } else if (type === 'P') {
      const n = p[1], rot = p[2] || 0;
      r = p[0] / 2; w = h = p[0];
      const pts = [];
      for (let k = 0; k < n; k++) pts.push(rotPt(r * Math.cos((2 * Math.PI * k) / n), r * Math.sin((2 * Math.PI * k) / n), rot));
      polyPath(path, pts);
    }
    return { paths: [path], r, w, h };
  }

  // ---------- Gerber ----------
  function parseGerber(text) {
    const out = { objects: [], attrs: {}, warnings: [], units: 'mm' };
    const apertures = {}, macros = {};
    let fmt = { xi: 3, xd: 6, yi: 3, yd: 6, trailing: false };
    let scale = 1;              // to mm
    let interp = 1;             // 1 linear, 2 CW, 3 CCW
    let region = null;          // array of contours while G36 is active
    let polarity = 'D';
    let cur = null;             // current aperture code
    let x = 0, y = 0;
    let pendingApAttrs = {};
    let objAttrs = {};
    const apFunc = {};

    const coord = (s, axis) => {
      if (s === undefined) return undefined;
      if (s.includes('.')) return parseFloat(s) * scale;
      const neg = s[0] === '-';
      let digits = s.replace(/^[-+]/, '');
      const dec = axis === 'x' ? fmt.xd : fmt.yd, int = axis === 'x' ? fmt.xi : fmt.yi;
      if (fmt.trailing) digits = digits.padEnd(int + dec, '0');
      const v = parseInt(digits, 10) / Math.pow(10, dec);
      return (neg ? -v : v) * scale;
    };

    // Split into extended (%...%) and normal (...*) blocks.
    const blocks = [];
    let i = 0;
    while (i < text.length) {
      const ch = text[i];
      if (ch === '%') {
        const end = text.indexOf('%', i + 1);
        if (end < 0) break;
        blocks.push({ ext: true, body: text.slice(i + 1, end) });
        i = end + 1;
      } else if (/\s/.test(ch)) {
        i++;
      } else {
        const end = text.indexOf('*', i);
        if (end < 0) break;
        blocks.push({ ext: false, body: text.slice(i, end).replace(/\s+/g, '') });
        i = end + 1;
      }
    }

    const emitDraw = (x0, y0, x1, y1, arc) => {
      if (region) {
        const c = region[region.length - 1];
        if (!c.length) c.push({ x: x0, y: y0 });
        c.push({ x: x1, y: y1, arc });
        return;
      }
      out.objects.push({ t: 'draw', x0, y0, x1, y1, arc, ap: apertures[cur], pol: polarity, net: objAttrs.N });
    };

    for (const b of blocks) {
      if (b.ext) {
        const parts = b.body.split('*').map((s) => s.trim()).filter((s) => s.length);
        if (!parts.length) continue;
        const head = parts[0];
        if (head.startsWith('FS')) {
          const m = /FS([LTD]?)([AI])X(\d)(\d)Y(\d)(\d)/.exec(head);
          if (m) fmt = { trailing: m[1] === 'T', xi: +m[3], xd: +m[4], yi: +m[5], yd: +m[6] };
        } else if (head.startsWith('MO')) {
          scale = head.startsWith('MOIN') ? 25.4 : 1;
          out.units = scale === 1 ? 'mm' : 'in';
        } else if (head.startsWith('AM')) {
          macros[head.slice(2)] = parts.slice(1);
        } else if (head.startsWith('AD')) {
          const m = /^ADD(\d+)([A-Za-z_.$][A-Za-z0-9_.$-]*),?(.*)$/.exec(head);
          if (!m) continue;
          const code = +m[1], type = m[2];
          const params = m[3] ? m[3].split('X').map(parseFloat) : [];
          let shape;
          if (['C', 'R', 'O', 'P'].includes(type)) {
            const p = params.map((v, k) => (type === 'P' && k > 0 ? v : v * scale));
            shape = standardShape(type, p);
          } else if (macros[type]) {
            shape = macroShape(macros[type], params, scale);
            shape.w = shape.h = shape.r * 2;
          } else {
            out.warnings.push('unknown aperture ' + type);
            shape = standardShape('C', [0.1]);
          }
          apertures[code] = { code, type, shape, func: pendingApAttrs.AperFunction || '' };
          apFunc[code] = apertures[code].func;
        } else if (head.startsWith('LP')) {
          polarity = head[2] === 'C' ? 'C' : 'D';
        } else if (head.startsWith('TF')) {
          const [k, ...v] = head.slice(3).split(',');
          out.attrs[k] = v.join(',');
        } else if (head.startsWith('TA')) {
          const [k, ...v] = head.slice(3).split(',');
          pendingApAttrs[k] = v.join(',');
        } else if (head.startsWith('TO')) {
          const [k, ...v] = head.slice(3).split(',');
          objAttrs[k.replace(/^\./, '')] = v;
        } else if (head.startsWith('TD')) {
          const k = head.slice(2).replace(/^\./, '');
          if (!k) { objAttrs = {}; pendingApAttrs = {}; }
          else { delete objAttrs[k]; delete pendingApAttrs[k.replace(/^\./, '')]; delete pendingApAttrs['.' + k]; }
        } else if (head.startsWith('SR')) {
          if (!/^SR(X1Y1)?(I0J0)?$/.test(head) && head !== 'SR') out.warnings.push('step-and-repeat is not supported');
        }
        continue;
      }

      let s = b.body;
      if (!s || s.startsWith('G04') || s.startsWith('G4 ')) continue;
      if (/^M0?2$/.test(s)) break;
      // Modal G codes may sit in front of coordinates.
      let g;
      while ((g = /^G0?(\d+)/.exec(s))) {
        const n = +g[1];
        if (n === 1 || n === 2 || n === 3) interp = n;
        else if (n === 36) region = [[]];
        else if (n === 37) {
          if (region) {
            const contours = region.filter((c) => c.length > 2);
            if (contours.length) out.objects.push({ t: 'region', contours, pol: polarity, net: objAttrs.N });
          }
          region = null;
        } else if (n === 54 || n === 55 || n === 70 || n === 71 || n === 74 || n === 75 || n === 90 || n === 91) {
          if (n === 70) { scale = 25.4; out.units = 'in'; }
          if (n === 71) { scale = 1; out.units = 'mm'; }
        }
        s = s.slice(g[0].length);
      }
      if (!s) continue;
      const dsel = /^D(\d+)$/.exec(s);
      if (dsel && +dsel[1] >= 10) { cur = +dsel[1]; continue; }
      const m = /^(?:X([-+]?[\d.]+))?(?:Y([-+]?[\d.]+))?(?:I([-+]?[\d.]+))?(?:J([-+]?[\d.]+))?(?:D0?([123]))?$/.exec(s);
      if (!m) continue;
      const nx = m[1] !== undefined ? coord(m[1], 'x') : x;
      const ny = m[2] !== undefined ? coord(m[2], 'y') : y;
      const ii = m[3] !== undefined ? coord(m[3], 'x') : 0;
      const jj = m[4] !== undefined ? coord(m[4], 'y') : 0;
      const d = m[5] ? +m[5] : 1;
      if (d === 1) {
        const arc = interp === 1 ? null : { cx: x + ii, cy: y + jj, cw: interp === 2 };
        emitDraw(x, y, nx, ny, arc);
      } else if (d === 2) {
        if (region) {
          const last = region[region.length - 1];
          if (last.length) region.push([]);
        }
      } else if (d === 3) {
        const ap = apertures[cur];
        if (ap) {
          out.objects.push({
            t: 'flash', x: nx, y: ny, ap, pol: polarity,
            net: objAttrs.N ? objAttrs.N.join(',') : undefined,
            pin: objAttrs.P ? objAttrs.P.slice(0, 2).join('.') : undefined,
            func: ap.func,
          });
        }
      }
      x = nx; y = ny;
    }
    return out;
  }

  // ---------- Excellon ----------
  // plated: default for the whole file (from its name). KiCad's mixed files mark each
  // tool with a "; #@! TA.AperFunction,Plated,..." or "NonPlated" comment before it.
  function parseExcellon(text, plated) {
    const holes = [], tools = {};
    let scale = 1, tool = null, lz = true, decimals = 3, ints = 3, header = true;
    let fileFunction = null, toolPlating = null;
    const num = (s) => {
      if (s.includes('.')) return parseFloat(s) * scale;
      const neg = s[0] === '-';
      const d = s.replace(/^[-+]/, '');
      const v = lz ? parseInt(d.padEnd(ints + decimals, '0'), 10) / Math.pow(10, decimals) : parseInt(d, 10) / Math.pow(10, decimals);
      return (neg ? -v : v) * scale;
    };
    let lastX = 0, lastY = 0;
    for (const raw of text.split(/\r?\n/)) {
      const line = raw.trim();
      if (!line) continue;
      if (line.startsWith(';')) {
        let m;
        if ((m = /TF\.FileFunction,(\w+)/.exec(line))) fileFunction = m[1];
        if ((m = /TA\.AperFunction,(\w+)/.exec(line))) toolPlating = m[1] === 'Plated' ? true : m[1] === 'NonPlated' ? false : null;
        continue;
      }
      if (/^(METRIC|M71)/.test(line)) { scale = 1; ints = 3; decimals = 3; if (/TZ/.test(line)) lz = false; if (/LZ/.test(line)) lz = true; const f = /0+\.(0+)/.exec(line); if (f) decimals = f[1].length; }
      else if (/^(INCH|M72)/.test(line)) { scale = 25.4; ints = 2; decimals = 4; if (/TZ/.test(line)) lz = false; if (/LZ/.test(line)) lz = true; }
      if (line === '%' || line === 'M95') { header = false; continue; }
      const td = /^T(\d+)(?:F[\d.]+)?(?:S[\d.]+)?C([\d.]+)/.exec(line);
      if (td) {
        const filePlated = fileFunction === 'NonPlated' ? false : fileFunction === 'Plated' ? true : plated;
        tools[+td[1]] = { d: parseFloat(td[2]) * scale, plated: toolPlating ?? filePlated };
        toolPlating = null;
        continue;
      }
      const ts = /^T(\d+)$/.exec(line);
      if (ts) { tool = +ts[1]; header = false; continue; }
      if (header) continue;
      const mx = /X([-+]?[\d.]+)/.exec(line), my = /Y([-+]?[\d.]+)/.exec(line);
      if ((mx || my) && !/^G0?0/.test(line) && !/^M1[56]/.test(line)) {
        const x = mx ? num(mx[1]) : lastX, y = my ? num(my[1]) : lastY;
        lastX = x; lastY = y;
        const t = tools[tool] || { d: 0.3, plated };
        holes.push({ x, y, d: t.d, plated: t.plated });
      }
    }
    return { holes };
  }

  // ---------- Drawing ----------
  // Draws a parsed layer into ctx, whose transform maps Gerber mm to pixels.
  // dark/clear: fill styles for the two polarities (clear defaults to cutting out).
  function drawLayer(ctx, layer, color, opts = {}) {
    const minW = opts.minWidth || 0;
    for (const o of layer.objects) {
      if (o.pol === 'C') { ctx.globalCompositeOperation = 'destination-out'; ctx.fillStyle = ctx.strokeStyle = '#000'; }
      else { ctx.globalCompositeOperation = 'source-over'; ctx.fillStyle = ctx.strokeStyle = color; }
      if (o.t === 'flash') {
        ctx.save();
        ctx.translate(o.x, o.y);
        for (const p of o.ap.shape.paths) ctx.fill(p);
        ctx.restore();
      } else if (o.t === 'draw') {
        const ap = o.ap;
        if (!ap) continue;
        const w = Math.max(minW, ap.type === 'R' ? Math.min(ap.shape.w, ap.shape.h) : ap.shape.w || ap.shape.r * 2);
        ctx.lineWidth = w;
        ctx.lineCap = ap.type === 'R' ? 'square' : 'round';
        ctx.lineJoin = 'round';
        ctx.beginPath();
        ctx.moveTo(o.x0, o.y0);
        segTo(ctx, o);
        ctx.stroke();
      } else if (o.t === 'region') {
        ctx.beginPath();
        for (const c of o.contours) {
          ctx.moveTo(c[0].x, c[0].y);
          for (let k = 1; k < c.length; k++) segTo(ctx, { x0: c[k - 1].x, y0: c[k - 1].y, x1: c[k].x, y1: c[k].y, arc: c[k].arc });
          ctx.closePath();
        }
        ctx.fill('nonzero');
      }
    }
    ctx.globalCompositeOperation = 'source-over';
  }

  function segTo(ctx, o) {
    if (!o.arc) { ctx.lineTo(o.x1, o.y1); return; }
    const { cx, cy, cw } = o.arc;
    const r = Math.hypot(o.x0 - cx, o.y0 - cy);
    const a0 = Math.atan2(o.y0 - cy, o.x0 - cx);
    let a1 = Math.atan2(o.y1 - cy, o.x1 - cx);
    if (Math.abs(o.x1 - o.x0) < 1e-6 && Math.abs(o.y1 - o.y0) < 1e-6) a1 = a0 + (cw ? -2 * Math.PI : 2 * Math.PI);
    ctx.arc(cx, cy, r, a0, a1, cw);
  }

  // Extent of a layer (mm): [xmin, ymin, xmax, ymax].
  // centreOnly: ignore stroke widths (for the board outline, whose edge is the line's centre).
  function layerBounds(layer, centreOnly) {
    let b = [Infinity, Infinity, -Infinity, -Infinity];
    const add = (x, y, r = 0) => { b = [Math.min(b[0], x - r), Math.min(b[1], y - r), Math.max(b[2], x + r), Math.max(b[3], y + r)]; };
    for (const o of layer.objects) {
      if (o.t === 'flash') add(o.x, o.y, o.ap.shape.r);
      else if (o.t === 'draw') {
        const r = o.ap && !centreOnly ? (o.ap.shape.w || 0) / 2 : 0;
        add(o.x0, o.y0, r); add(o.x1, o.y1, r);
        if (o.arc) { const R = Math.hypot(o.x0 - o.arc.cx, o.y0 - o.arc.cy); add(o.arc.cx, o.arc.cy, R + r); }
      } else if (o.t === 'region') for (const c of o.contours) for (const p of c) add(p.x, p.y);
    }
    return b;
  }

  G.Gerber = { parseGerber, parseExcellon, drawLayer, layerBounds, evalExpr };
})(typeof window !== 'undefined' ? window : globalThis);
