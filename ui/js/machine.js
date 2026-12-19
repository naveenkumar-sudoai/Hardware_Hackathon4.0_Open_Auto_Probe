// Two machines with the same interface:
//   SimMachine    - virtual tester; moves are timed like the firmware's, and measurements
//                   come from the board's netlist (with any injected faults).
//   SerialMachine - the real tester over Web Serial, speaking the protocol in src/main.cpp.
// Interface: go(tipA, tipB, speed), z(depth), meas() -> {ohm, mv}, home(), stop(), raw(line),
// and fields tipA, tipB, depth (last known Z depth, mm), busy.
(function (G) {
  const Geo = G.Geo, M = Geo.M;
  const dist = (a, b) => Math.hypot(a[0] - b[0], a[1] - b[1]);
  const fmt = (v) => v.toFixed(2);

  class SimMachine {
    constructor() {
      this.kind = 'sim';
      this.tipA = [...M.HOME_TIP_A];
      this.tipB = [...M.HOME_TIP_B];
      this.depth = 0;
      this.speedup = 1;
      this.anim = null;
      this.truth = null;          // (tipA, tipB, depth) -> ohm
      this.log = () => {};
    }
    get connected() { return true; }
    get busy() { return !!this.anim; }
    _run(a) {
      return new Promise((res, rej) => { this.anim = { ...a, t: 0, res, rej }; });
    }
    async go(a, b, speed = 60) {
      const fa = [...this.tipA], fb = [...this.tipB];
      const d = Math.max(dist(fa, a), dist(fb, b));
      const check = Geo.checkMove(fa, fb, a, b, Math.max(8, Math.ceil(d / 2)));
      this.log(`> GO ${fmt(a[0])} ${fmt(a[1])} ${fmt(b[0])} ${fmt(b[1])}`, 'out');
      if (!check.ok) { this.log('ERR go ' + check.reason, 'err'); throw new Error('move refused: ' + check.reason); }
      await this._run({ type: 'go', fa, fb, ta: a, tb: b, dur: (1.5 * d) / speed * 1000 });
    }
    async z(depth) {
      this.log(`> Z ${fmt(depth)}`, 'out');
      const from = this.depth;
      await this._run({ type: 'z', from, to: depth, dur: Math.abs(depth - from) * M.HALF_STEPS_PER_MM * 1.5 });
    }
    async meas() {
      await this._run({ type: 'wait', dur: 35 });
      const ohm = this.truth ? this.truth(this.tipA, this.tipB, this.depth) : Infinity;
      const mv = isFinite(ohm) ? Math.round((3300 * ohm) / (1000 + ohm)) : 3100;
      this.log(`OK meas mv=${mv} ohm=${isFinite(ohm) ? ohm.toFixed(2) : 'inf'}`);
      return { ohm, mv };
    }
    async home() {
      await this.z(0);
      const path = G.Board.planMoves(this.tipA, this.tipB, M.HOME_TIP_A, M.HOME_TIP_B);
      if (path) for (const [a, b] of path) await this.go(a, b, 60);
      else { this.tipA = [...M.HOME_TIP_A]; this.tipB = [...M.HOME_TIP_B]; }
    }
    stop() {
      if (this.anim) { const r = this.anim.rej; this.anim = null; r(new Error('stopped')); }
    }
    async raw(line) { this.log('> ' + line, 'out'); this.log('# the simulator only takes moves from the app', 'sys'); }
    tick(dtMs) {
      const a = this.anim;
      if (!a) return;
      a.t += dtMs * this.speedup;
      const f = a.dur > 0 ? Math.min(1, a.t / a.dur) : 1;
      if (a.type === 'go') {
        const s = f * f * (3 - 2 * f);
        this.tipA = [a.fa[0] + (a.ta[0] - a.fa[0]) * s, a.fa[1] + (a.ta[1] - a.fa[1]) * s];
        this.tipB = [a.fb[0] + (a.tb[0] - a.fb[0]) * s, a.fb[1] + (a.tb[1] - a.fb[1]) * s];
      } else if (a.type === 'z') {
        this.depth = a.from + (a.to - a.from) * f;
      }
      if (f >= 1) { this.anim = null; a.res(); }
    }
  }

  class SerialMachine {
    constructor() {
      this.kind = 'serial';
      this.port = null;
      this.tipA = null;
      this.tipB = null;
      this.depth = 0;
      this.state = 'idle';
      this.us = [];
      this.waiters = [];
      this.log = () => {};
      this.onChange = () => {};
      this.onProgress = () => {};
      this.encoder = new TextEncoder();
    }
    get connected() { return !!this.port; }
    get busy() { return this.state !== 'idle'; }

    async connect() {
      // Only Espressif's built-in USB serial (the ESP32-C3) is offered, so the wrong port cannot be picked.
      const port = await navigator.serial.requestPort({ filters: [{ usbVendorId: 0x303a }] });
      const info = port.getInfo();
      this.log(`Opening USB ${(info.usbVendorId || 0).toString(16)}:${(info.usbProductId || 0).toString(16)} at 115200…`, 'sys');
      try {
        await port.open({ baudRate: 115200 });
      } catch (e) {
        throw new Error(`could not open the port (${e.message}). Something else has it open: close the PlatformIO serial monitor, other tabs using it, and try again.`);
      }
      // On the ESP32-C3's built-in USB, RTS high (with DTR low) holds the chip in reset.
      // Lower RTS so it runs; DTR alone does nothing unless the chip is reset.
      try { await port.setSignals({ requestToSend: false }); } catch (e) { this.log('Could not set RTS: ' + e.message, 'err'); }
      this.port = port;
      this.rx = [];
      this.writer = port.writable.getWriter();
      this.reader = port.readable.getReader();
      this.readDone = this._readLoop();
      // The board may still be starting (it homes its servos for ~2 s after a reset): retry.
      let ok = false;
      for (let i = 0; i < 5 && !ok; i++) {
        this.onProgress(`Waiting for the board (try ${i + 1} of 5)…`);
        try { await this.cmd('PING', 1500); ok = true; } catch (e) { if (!this.port) break; }
      }
      if (!ok) {
        const heard = this.rx.length ? `It sent: ${this.rx.slice(-3).map((l) => JSON.stringify(l)).join(', ')}` : 'Nothing at all came back';
        await this.disconnect();
        throw new Error(`no reply to PING in 7 s. ${heard}. If nothing came back, press the board's reset button and connect again.`);
      }
      this.poll = setInterval(() => this._poll(), 250);
      this.onChange();
    }
    async disconnect() {
      if (!this.port) return;
      clearInterval(this.poll);
      // Each step gets a time limit: a write stuck on an unresponsive board must not hang us.
      const limit = (p) => Promise.race([p, new Promise((r) => setTimeout(r, 1000))]).catch(() => {});
      await limit(this.reader.cancel());
      await limit(this.readDone);
      await limit(this.writer.abort());
      try { this.writer.releaseLock(); } catch {}
      await limit(this.port.close());
      this.port = null;
      for (const w of this.waiters) w.rej(new Error('disconnected'));
      this.waiters = [];
      this.onChange();
    }
    async _readLoop() {
      const dec = new TextDecoder();
      let buf = '';
      try {
        while (true) {
          const { value, done } = await this.reader.read();
          if (done) break;
          buf += dec.decode(value, { stream: true });
          const lines = buf.split('\n');
          buf = lines.pop();
          for (const l of lines) this._line(l.replace(/\r$/, ''));
        }
      } catch (e) {
        this.log('Read error: ' + e.message, 'err');
      } finally {
        this.reader.releaseLock();
      }
    }
    _line(l) {
      if (this.rx) { this.rx.push(l); if (this.rx.length > 20) this.rx.shift(); }
      const m = /^(OK|ERR) (\S+)/.exec(l);
      if (m && m[2] === 'status') { this.statusPending = false; this._status(l); return; }
      this.log(l, m && m[1] === 'ERR' ? 'err' : '');
      if (!m) return;
      const k = this.waiters.findIndex((w) => w.name === m[2]);
      if (k < 0) return;
      const w = this.waiters.splice(k, 1)[0];
      clearTimeout(w.timer);
      m[1] === 'OK' ? w.res(l) : w.rej(new Error(l.slice(4)));
    }
    _status(l) {
      const get = (k) => (new RegExp(`\\b${k}=(\\S+)`).exec(l) || [])[1];
      const pt = (s) => (s && s !== '?' ? s.split(',').map(Number) : null);
      this.state = get('state') || 'idle';
      this.tipA = pt(get('a'));
      this.tipB = pt(get('b'));
      this.depth = parseFloat(get('z')) || 0;
      this.us = (get('us') || '').split(',').map(Number);
      this.onChange();
    }
    _poll() {
      if (!this.port || this.statusPending) return;
      this.statusPending = true;
      setTimeout(() => (this.statusPending = false), 2000);
      this._write('STATUS');
    }
    async _write(line) {
      try { await this.writer.write(this.encoder.encode(line + '\n')); } catch (e) { this.log('Write error: ' + e.message, 'err'); }
    }
    cmd(line, timeout = 30000) {
      if (!this.port) return Promise.reject(new Error('not connected'));
      const name = line.trim().split(/\s+/)[0].toLowerCase();
      this.log('> ' + line, 'out');
      return new Promise((res, rej) => {
        const w = { name, res, rej };
        w.timer = setTimeout(() => {
          const k = this.waiters.indexOf(w);
          if (k >= 0) this.waiters.splice(k, 1);
          rej(new Error('no reply to ' + line));
        }, timeout);
        this.waiters.push(w);
        this._write(line);
      });
    }
    go(a, b, speed = 60) {
      const d = Math.max(dist(this.tipA || a, a), dist(this.tipB || b, b));
      return this.cmd(`GO ${fmt(a[0])} ${fmt(a[1])} ${fmt(b[0])} ${fmt(b[1])} ${speed}`, 5000 + (3000 * d) / speed);
    }
    z(depth) {
      return this.cmd(`Z ${fmt(depth)}`, 5000 + Math.abs(depth - this.depth) * M.HALF_STEPS_PER_MM * 3);
    }
    async meas() {
      const l = await this.cmd('MEAS', 3000);
      const mv = +(/mv=(-?\d+)/.exec(l) || [])[1];
      const o = (/ohm=(\S+)/.exec(l) || [])[1];
      return { ohm: o === 'inf' ? Infinity : parseFloat(o), mv };
    }
    home() { return this.cmd('HOME', 60000); }
    stop() { if (this.port) this._write('STOP'); }
    raw(line) { return this.cmd(line, 60000).catch(() => {}); }
    tick() {}
  }

  G.Machines = { SimMachine, SerialMachine };
})(typeof window !== 'undefined' ? window : globalThis);
