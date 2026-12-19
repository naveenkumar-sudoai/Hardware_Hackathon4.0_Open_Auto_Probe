// Top view of the machine (machine mm, y up) with the board, test points and both arms.
(function (G) {
  const Geo = G.Geo, M = Geo.M;
  const ARM_COLORS = ['#2563eb', '#ea580c'];

  class View {
    constructor(canvas) {
      this.cv = canvas;
      this.ctx = canvas.getContext('2d');
      this.board = null;
      this.place = null;
      this.layers = [];
      this.plan = null;
      this.status = new Map();     // test index -> 'pass' | 'fail' | 'run'
      this.highlight = null;       // test index
      this.hoverPad = null;
      this.showReach = false;
      this.fitView();
      this._mouse();
    }

    fitView() { this.view = { x: 0, y: 150, s: 0 }; }

    setBoard(board, place) {
      this.board = board;
      this.place = place;
      this.layers = [];
      if (!board) return;
      // Pre-render each layer once, in board mm, at a fixed resolution.
      const k = Math.min(16, 2400 / Math.max(board.size[0], board.size[1]));
      const [x0, , , y1] = board.bbox;
      const W = Math.ceil(board.size[0] * k) + 2, H = Math.ceil(board.size[1] * k) + 2;
      const render = (layer, color) => {
        const c = new OffscreenCanvas(W, H), x = c.getContext('2d');
        x.setTransform(k, 0, 0, -k, -x0 * k + 1, y1 * k + 1);
        G.Gerber.drawLayer(x, layer, color, { minWidth: 1 / k });
        return c;
      };
      const bottom = board.copper.find((l) => l.side === 'bottom');
      const top = board.copper.find((l) => l.side === 'top');
      if (bottom) this.layers.push({ img: render(bottom, 'rgba(150,180,140,0.55)') });
      if (top) this.layers.push({ img: render(top, '#c9a25c') });
      if (board.silk.top) this.layers.push({ img: render(board.silk.top, 'rgba(255,255,255,0.75)') });
      if (board.profile) this.layers.push({ img: render(board.profile, '#f3d250') });
      this.layerK = k;
    }

    // ---------- Coordinates ----------
    scale() {
      const r = this.cv.getBoundingClientRect();
      const fit = Math.min(r.width / 300, r.height / 380);
      return { r, s: fit * Math.pow(1.2, this.view.s) };
    }
    toScreen(x, y) {
      const { r, s } = this.scale();
      return [r.width / 2 + (x - this.view.x) * s, r.height / 2 - (y - this.view.y) * s];
    }
    toMachine(px, py) {
      const { r, s } = this.scale();
      return [this.view.x + (px - r.width / 2) / s, this.view.y - (py - r.height / 2) / s];
    }

    _mouse() {
      let drag = null;
      this.cv.addEventListener('wheel', (e) => {
        e.preventDefault();
        const rect = this.cv.getBoundingClientRect();
        const before = this.toMachine(e.clientX - rect.left, e.clientY - rect.top);
        this.view.s = Math.max(-2, Math.min(14, this.view.s + (e.deltaY < 0 ? 1 : -1)));
        const after = this.toMachine(e.clientX - rect.left, e.clientY - rect.top);
        this.view.x += before[0] - after[0];
        this.view.y += before[1] - after[1];
      }, { passive: false });
      this.cv.addEventListener('pointerdown', (e) => { drag = { x: e.clientX, y: e.clientY, vx: this.view.x, vy: this.view.y, moved: false }; this.cv.setPointerCapture(e.pointerId); });
      this.cv.addEventListener('pointermove', (e) => {
        const rect = this.cv.getBoundingClientRect();
        if (drag) {
          const { s } = this.scale();
          if (Math.abs(e.clientX - drag.x) + Math.abs(e.clientY - drag.y) > 3) drag.moved = true;
          this.view.x = drag.vx - (e.clientX - drag.x) / s;
          this.view.y = drag.vy + (e.clientY - drag.y) / s;
        }
        this.mouse = this.toMachine(e.clientX - rect.left, e.clientY - rect.top);
        this.hoverPad = this.padAt(this.mouse);
        this.onHover?.(this.hoverPad, this.mouse);
      });
      this.cv.addEventListener('pointerup', (e) => {
        if (drag && !drag.moved) {
          const rect = this.cv.getBoundingClientRect();
          const p = this.toMachine(e.clientX - rect.left, e.clientY - rect.top);
          this.onClick?.(p, this.padAt(p), e);
        }
        drag = null;
      });
      this.cv.addEventListener('dblclick', () => this.fitView());
    }

    padAt(p) {
      if (!this.board || !this.place) return null;
      let best = null, bd = Infinity;
      this.board.pads.forEach((pad, i) => {
        if (pad.side !== 'top') return;
        const m = this.place.toMachine(pad.x, pad.y);
        const d = Math.hypot(m[0] - p[0], m[1] - p[1]);
        if (d < Math.max(pad.r, 0.6) && d < bd) { bd = d; best = i; }
      });
      return best;
    }

    // ---------- Drawing ----------
    draw(machine) {
      const cv = this.cv, ctx = this.ctx, dpr = window.devicePixelRatio || 1;
      const r = cv.getBoundingClientRect();
      if (cv.width !== Math.round(r.width * dpr) || cv.height !== Math.round(r.height * dpr)) {
        cv.width = Math.round(r.width * dpr);
        cv.height = Math.round(r.height * dpr);
      }
      const { s } = this.scale();
      ctx.setTransform(1, 0, 0, 1, 0, 0);
      ctx.fillStyle = '#f6f7f9';
      ctx.fillRect(0, 0, cv.width, cv.height);
      ctx.setTransform(dpr * s, 0, 0, -dpr * s, dpr * (r.width / 2 - this.view.x * s), dpr * (r.height / 2 + this.view.y * s));
      const px = 1 / s;   // one screen pixel in mm

      const rect = (x0, y0, x1, y1, fill, stroke) => {
        ctx.beginPath(); ctx.rect(x0, y0, x1 - x0, y1 - y0);
        if (fill) { ctx.fillStyle = fill; ctx.fill(); }
        if (stroke) { ctx.strokeStyle = stroke; ctx.lineWidth = px; ctx.stroke(); }
      };

      // Frame (from the CAD)
      rect(-108, -28, 108, 328, '#e3e6eb', '#c3c8d0');
      for (const y of [0, 300]) for (const sx of [-1, 1]) rect(sx * 20.35, y - 23, sx * 100.35, y + 23, '#cfd4dc', '#b5bcc7');
      rect(-62, 98, 62, 202, '#d4d8df', '#b5bcc7');
      ctx.fillStyle = '#9aa3b2';
      ctx.beginPath(); ctx.rect(-56, 104, 6, 46); ctx.rect(-56, 104, 66, 6); ctx.fill();
      ctx.setLineDash([3 * px, 3 * px]);
      rect(M.DATUM[0], M.DATUM[1], M.DATUM[0] + M.POCKET[0], M.DATUM[1] + M.POCKET[1], null, '#8a93a3');
      ctx.setLineDash([]);

      if (this.showReach) this._drawReach(ctx);

      // Board
      if (this.board && this.place) {
        ctx.save();
        ctx.transform(...this.place.matrix);
        const [x0, y0, x1, y1] = this.board.bbox;
        ctx.fillStyle = '#1f5132';
        ctx.fillRect(x0, y0, x1 - x0, y1 - y0);
        const k = this.layerK;
        ctx.transform(1 / k, 0, 0, -1 / k, x0 - 1 / k, y1 + 1 / k);
        ctx.imageSmoothingEnabled = true;
        for (const l of this.layers) ctx.drawImage(l.img, 0, 0);
        ctx.restore();
        this._drawPads(ctx, px);
      }

      // Current / highlighted test
      const plan = this.plan;
      const showTest = (i, color, width) => {
        const t = plan?.tests[i];
        if (!t) return;
        ctx.strokeStyle = color; ctx.lineWidth = width * px;
        ctx.beginPath(); ctx.moveTo(...t.a); ctx.lineTo(...t.b); ctx.stroke();
      };
      if (this.highlight !== null && this.highlight !== undefined) showTest(this.highlight, '#7c3aed', 3);

      // Arms
      if (machine) {
        const tips = [machine.tipA, machine.tipB];
        tips.forEach((tip, arm) => tip && this._drawArm(ctx, arm, tip, machine.depth, px));
        if (tips[0] && tips[1] && machine.depth > 1) {
          const st = this.status.get(this.current);
          ctx.strokeStyle = st === 'fail' ? '#dc2626' : st === 'pass' ? '#16a34a' : 'rgba(124,58,237,0.6)';
          ctx.lineWidth = 2 * px;
          ctx.setLineDash([4 * px, 3 * px]);
          ctx.beginPath(); ctx.moveTo(...tips[0]); ctx.lineTo(...tips[1]); ctx.stroke();
          ctx.setLineDash([]);
        }
      }

      // Scale bar
      ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
      ctx.fillStyle = '#6b7280';
      ctx.font = '11px system-ui, sans-serif';
      const bar = s * 10;
      ctx.fillRect(12, r.height - 18, bar, 2);
      ctx.fillText('10 mm', 12 + bar + 6, r.height - 14);
    }

    _drawPads(ctx, px) {
      const b = this.board;
      const tested = this.testedPads || new Map();
      b.pads.forEach((p, i) => {
        if (p.side !== 'top' || !p.testable) return;
        const [x, y] = this.place.toMachine(p.x, p.y);
        const st = tested.get(i);
        const unreachable = this.plan?.report.unreachablePads.includes(i);
        ctx.beginPath();
        ctx.arc(x, y, Math.max(0.35, 3 * px), 0, 2 * Math.PI);
        ctx.fillStyle = st === 'fail' ? '#dc2626' : st === 'pass' ? '#22c55e' : unreachable ? '#6b7280' : 'rgba(255,255,255,0.9)';
        ctx.fill();
        ctx.lineWidth = px;
        ctx.strokeStyle = 'rgba(0,0,0,0.45)';
        ctx.stroke();
      });
      if (this.hoverPad !== null) {
        const p = b.pads[this.hoverPad];
        const [x, y] = this.place.toMachine(p.x, p.y);
        ctx.strokeStyle = '#7c3aed'; ctx.lineWidth = 2 * px;
        ctx.beginPath(); ctx.arc(x, y, Math.max(p.r, 6 * px), 0, 2 * Math.PI); ctx.stroke();
        // The rest of that pad's net
        if (p.netName) {
          ctx.fillStyle = 'rgba(124,58,237,0.55)';
          for (const j of b.nets.get(p.netName) || []) {
            const q = b.pads[j];
            if (q.side !== 'top') continue;
            const m = this.place.toMachine(q.x, q.y);
            ctx.beginPath(); ctx.arc(m[0], m[1], Math.max(0.5, 4 * px), 0, 2 * Math.PI); ctx.fill();
          }
        }
      }
    }

    _drawArm(ctx, arm, tip, depth, px) {
      const pose = Geo.armPose(arm, tip);
      const col = ARM_COLORS[arm];
      if (!pose.ok) {
        ctx.fillStyle = col;
        ctx.beginPath(); ctx.arc(tip[0], tip[1], 2, 0, 2 * Math.PI); ctx.fill();
        return;
      }
      const m = pose.machine;
      const line = (a, b, w, c) => { ctx.strokeStyle = c; ctx.lineWidth = w; ctx.lineCap = 'round'; ctx.beginPath(); ctx.moveTo(...a); ctx.lineTo(...b); ctx.stroke(); };
      // Servo horns and proximal links (lower), distal links (upper), then the head.
      for (const [S, E] of [[m.SL, m.EL], [m.SR, m.ER]]) {
        line(S, E, 12, col + '55');
        ctx.fillStyle = '#4b5563'; ctx.beginPath(); ctx.arc(S[0], S[1], 6, 0, 2 * Math.PI); ctx.fill();
      }
      line(m.EL, m.P, 9, col + 'aa');
      line(m.ER, m.P, 9, col + '88');
      for (const E of [m.EL, m.ER]) { ctx.fillStyle = '#374151'; ctx.beginPath(); ctx.arc(E[0], E[1], 2.2, 0, 2 * Math.PI); ctx.fill(); }
      ctx.fillStyle = col + '40'; ctx.strokeStyle = col; ctx.lineWidth = 1.2 * px;
      for (const box of m.boxes) {
        ctx.beginPath(); box.forEach((c, k) => (k ? ctx.lineTo(...c) : ctx.moveTo(...c))); ctx.closePath(); ctx.fill(); ctx.stroke();
      }
      ctx.fillStyle = '#111827'; ctx.beginPath(); ctx.arc(m.P[0], m.P[1], 1.6, 0, 2 * Math.PI); ctx.fill();
      // Probe tip; the halo shrinks as it comes down to the board.
      const contact = this.contactDepth ?? Geo.contactDepth(1.6);
      const height = Math.max(0, contact - depth);
      ctx.strokeStyle = col; ctx.lineWidth = 1.5 * px;
      ctx.beginPath(); ctx.arc(tip[0], tip[1], 0.8 + height * 0.25, 0, 2 * Math.PI); ctx.stroke();
      ctx.fillStyle = height < 0.3 ? '#facc15' : col;
      ctx.beginPath(); ctx.arc(tip[0], tip[1], Math.max(0.5, 2.5 * px), 0, 2 * Math.PI); ctx.fill();
    }

    // Where each arm can put its tip (cached).
    _drawReach(ctx) {
      if (!this.reachImg) {
        const step = 2, pts = [[], []];
        for (let x = -100; x <= 100; x += step)
          for (let y = 60; y <= 240; y += step)
            for (const arm of [0, 1]) if (Geo.armPose(arm, [x, y]).ok) pts[arm].push([x, y]);
        this.reachImg = { pts, step };
      }
      const { pts, step } = this.reachImg;
      pts.forEach((list, arm) => {
        ctx.fillStyle = arm ? 'rgba(234,88,12,0.10)' : 'rgba(37,99,235,0.10)';
        for (const [x, y] of list) ctx.fillRect(x - step / 2, y - step / 2, step, step);
      });
    }
  }

  G.View = View;
})(typeof window !== 'undefined' ? window : globalThis);
