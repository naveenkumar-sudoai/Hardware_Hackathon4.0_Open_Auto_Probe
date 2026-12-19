// Page logic: load a board, place it, plan the tests, run them on the simulator or the machine.
(function () {
  const $ = (id) => document.getElementById(id);
  const { Geo, Board, View, Machines, Zip, Demo } = window;
  const dist = (a, b) => Math.hypot(a[0] - b[0], a[1] - b[1]);
  const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
  const esc = (s) => String(s ?? '').replace(/[&<>"]/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' }[c]));

  const sim = new Machines.SimMachine();
  const serial = new Machines.SerialMachine();
  let machine = sim;
  let board = null, place = null, plan = null, results = [];
  let faults = { opens: [], shorts: [] };
  const run = { active: false, paused: false, index: -1 };
  const view = new View($('view'));
  window.app = { get board() { return board; }, get plan() { return plan; }, get results() { return results; }, sim, serial, view, run: () => start() };

  // ---------- Console ----------
  function log(text, cls = '') {
    const el = $('log');
    const atBottom = el.scrollHeight - el.scrollTop - el.clientHeight < 20;
    const d = document.createElement('div');
    if (cls) d.className = cls;
    d.textContent = text;
    el.appendChild(d);
    while (el.childElementCount > 1500) el.firstChild.remove();
    if (atBottom) el.scrollTop = el.scrollHeight;
  }
  sim.log = serial.log = log;
  $('cmd-form').onsubmit = (e) => {
    e.preventDefault();
    const c = $('cmd').value.trim();
    if (c) machine.raw(c);
    $('cmd').value = '';
  };

  // ---------- Options ----------
  const num = (id) => parseFloat($(id).value);
  const opts = () => ({
    continuity: $('opt-cont').checked, isolation: $('opt-iso').checked,
    isoGap: num('opt-gap'), contMax: num('opt-cmax'), isoMin: num('opt-imin'),
    overtravel: num('opt-over'), lift: num('opt-lift'), speed: num('opt-speed'), thickness: num('thick'),
    clearance: num('opt-clear'), padMargin: num('opt-margin'),
  });

  // ---------- Loading a board ----------
  async function readFiles(list) {
    const files = [];
    for (const f of list) {
      if (/\.zip$/i.test(f.name)) {
        for (const z of await Zip.readZip(await f.arrayBuffer())) files.push({ name: z.name, text: new TextDecoder().decode(z.data) });
      } else {
        files.push({ name: f.name, text: await f.text() });
      }
    }
    return files;
  }

  function setBoard(files) {
    let b;
    try {
      b = Board.loadBoard(files);
    } catch (e) {
      $('board-info').hidden = false;
      $('board-info').innerHTML = `<span class="bad">${esc(e.message)}</span>`;
      log('Could not load the board: ' + e.message, 'err');
      return;
    }
    board = b;
    faults = { opens: [], shorts: [] };
    // Pick a rotation that fits the fixture pocket.
    const fitsAt = (r) => Board.placement(b, r, [0, 0]).fits;
    if (!fitsAt(+$('rot').value)) { const r = [0, 90, 180, 270].find(fitsAt); if (r !== undefined) $('rot').value = r; }
    const tp = b.pads.filter((p) => p.testable).length;
    const multi = [...b.nets.values()].filter((v) => v.length > 1).length;
    $('board-info').hidden = false;
    $('board-info').innerHTML =
      `<b>${esc(b.name)}</b> · ${b.size[0].toFixed(1)} × ${b.size[1].toFixed(1)} mm<br>` +
      `${b.pads.length} pads, <b>${tp}</b> probe-able on top · ${b.nets.size} nets (${multi} with 2+ pads)<br>` +
      `Nets from: ${esc(b.netSource)} · ${b.holes.length} drill holes` +
      `<div class="files">${b.files.map((f) => `${esc(f.name)}: ${f.kind}${f.side ? ' ' + f.side : ''}`).join('<br>')}</div>` +
      (b.warnings.length ? `<div class="bad">${b.warnings.slice(0, 5).map(esc).join('<br>')}</div>` : '') +
      (!b.mask.top ? '<div class="bad">No top solder mask file: every top pad (except vias) is treated as probe-able.</div>' : '');
    log(`Loaded ${b.name}: ${b.pads.length} pads, ${b.nets.size} nets (${b.netSource}).`, 'sys');
    updatePlacement();
  }

  function updatePlacement() {
    if (!board) return;
    place = Board.placement(board, +$('rot').value, [num('offx') || 0, num('offy') || 0]);
    view.setBoard(board, place);
    view.contactDepth = Geo.contactDepth(num('thick'));
    $('fit').hidden = place.fits;
    $('fit').textContent = `The board is ${place.size[0].toFixed(1)} × ${place.size[1].toFixed(1)} mm here; the pocket takes 100 × 80. Try another rotation.`;
    clearPlan();
    sim.truth = makeTruth();
    updateButtons();
  }
  ['rot', 'offx', 'offy', 'thick'].forEach((id) => $(id).addEventListener('change', updatePlacement));
  ['opt-cont', 'opt-iso', 'opt-gap', 'opt-over', 'opt-lift', 'opt-speed', 'opt-clear', 'opt-margin'].forEach((id) => $(id).addEventListener('change', () => { if (plan) clearPlan(); }));

  $('files').addEventListener('change', async (e) => { if (e.target.files.length) setBoard(await readFiles(e.target.files)); e.target.value = ''; });
  const drop = $('drop');
  drop.addEventListener('dragover', (e) => { e.preventDefault(); drop.classList.add('over'); });
  drop.addEventListener('dragleave', () => drop.classList.remove('over'));
  drop.addEventListener('drop', async (e) => {
    e.preventDefault();
    drop.classList.remove('over');
    if (e.dataTransfer.files.length) setBoard(await readFiles(e.dataTransfer.files));
  });
  $('demo').onclick = () => setBoard(Demo.demoBoardFiles());

  // ---------- Simulated board (what the simulator's meter "sees") ----------
  function padUnder(tip) {
    if (!board) return null;
    const [x, y] = place.toBoard(tip[0], tip[1]);
    let best = null, bd = Infinity;
    board.pads.forEach((p, i) => {
      if (p.side !== 'top' || !p.exposed) return;
      const dx = Math.abs(x - p.x), dy = Math.abs(y - p.y);
      const hw = Math.max(0.25, p.w / 2), hh = Math.max(0.25, p.h / 2);
      if (dx <= hw && dy <= hh && dx + dy < bd) { bd = dx + dy; best = i; }
    });
    return best;
  }
  function makeTruth() {
    const parent = new Map();
    const find = (n) => { while (parent.has(n) && parent.get(n) !== n) n = parent.get(n); return n; };
    for (const [a, b] of faults.shorts) parent.set(find(a), find(b));
    return (ta, tb, depth) => {
      if (depth < Geo.contactDepth(num('thick')) - 0.05) return Infinity;   // not touching yet
      const pa = padUnder(ta), pb = padUnder(tb);
      if (pa === null || pb === null) return Infinity;
      if (faults.opens.includes(pa) || faults.opens.includes(pb)) return Infinity;
      const na = board.pads[pa].netName, nb = board.pads[pb].netName;
      if (pa !== pb && (!na || !nb || find(na) !== find(nb))) return Infinity;
      const shortR = na !== nb ? 0.6 : 0;
      return 0.12 + 0.004 * dist(ta, tb) + shortR + Math.random() * 0.06;
    };
  }

  $('fault-add').onclick = () => {
    if (!board) return;
    const nets = [...board.nets.entries()].filter(([, idx]) => idx.filter((i) => board.pads[i].testable).length >= 2);
    if (nets.length) {
      const [net, idx] = nets[Math.floor(Math.random() * nets.length)];
      const cand = idx.filter((i) => board.pads[i].testable && !faults.opens.includes(i));
      const pad = cand[Math.floor(Math.random() * cand.length)];
      faults.opens.push(pad);
      log(`Fault injected: ${padName(pad)} cut off from ${net}`, 'sys');
    }
    const iso = plan ? plan.tests.filter((t) => t.kind === 'iso') : [];
    if (iso.length) {
      const t = iso[Math.floor(Math.random() * iso.length)];
      faults.shorts.push([t.net, t.netB]);
      log(`Fault injected: short between ${t.net} and ${t.netB}`, 'sys');
    } else {
      const names = [...board.nets.keys()];
      if (names.length > 1) {
        const a = names[Math.floor(Math.random() * names.length)];
        let b = a;
        while (b === a) b = names[Math.floor(Math.random() * names.length)];
        faults.shorts.push([a, b]);
        log(`Fault injected: short between ${a} and ${b}`, 'sys');
      }
    }
    sim.truth = makeTruth();
    showFaults();
  };
  $('fault-clear').onclick = () => { faults = { opens: [], shorts: [] }; sim.truth = makeTruth(); showFaults(); };
  // Faults the current plan cannot see are marked, so a "pass" is not a surprise.
  function showFaults() {
    const covered = new Set(), pairs = new Set();
    for (const t of plan?.tests || []) { covered.add(t.pa); covered.add(t.pb); if (t.kind === 'iso') pairs.add([t.net, t.netB].sort().join('\u0000')); }
    const blind = ' <i>(not covered by this plan)</i>';
    $('fault-list').innerHTML =
      faults.opens.map((i) => `<li>Open: ${esc(padName(i))} cut off from ${esc(board.pads[i].netName)}${plan && !covered.has(i) ? blind : ''}</li>`).join('') +
      faults.shorts.map(([a, b]) => `<li>Short: ${esc(a)} ↔ ${esc(b)}${plan && !pairs.has([a, b].sort().join('\u0000')) ? ' <i>(only found if an isolation test spans these nets)</i>' : ''}</li>`).join('');
  }

  // ---------- Plan ----------
  function padName(i) {
    const p = board.pads[i];
    return p.pin ? p.pin : `(${p.x.toFixed(2)}, ${p.y.toFixed(2)})`;
  }

  function clearPlan() {
    plan = null;
    view.plan = null;
    view.testedPads = new Map();
    view.highlight = null;
    results = [];
    $('plan-info').hidden = true;
    renderResults();
    updateButtons();
  }

  $('build').onclick = () => {
    if (!board) return;
    $('build').disabled = true;
    $('build').textContent = 'Planning…';
    setTimeout(() => {
      try {
        plan = Board.buildPlan(board, place, opts());
      } catch (e) {
        log('Planning failed: ' + e.message, 'err');
        console.error(e);
      }
      $('build').textContent = 'Build plan';
      if (!plan) { updateButtons(); return; }
      view.plan = plan;
      view.testedPads = new Map();
      results = plan.tests.map(() => null);
      const r = plan.report;
      const nc = plan.tests.filter((t) => t.kind === 'cont').length, ni = plan.tests.length - nc;
      const mins = r.seconds / 60;
      $('plan-info').hidden = false;
      $('plan-info').innerHTML =
        `<b>${plan.tests.length}</b> tests: ${nc} continuity, ${ni} isolation · about <b>${mins < 1 ? Math.round(r.seconds) + ' s' : mins.toFixed(1) + ' min'}</b><br>` +
        `${r.netsChecked} nets checked · planned in ${Math.round(r.ms)} ms` +
        (r.unreachablePads.length ? `<div class="bad">${r.unreachablePads.length} pads out of reach</div>` : '') +
        (r.untestableNets.length ? `<div class="bad">${r.untestableNets.length} nets have fewer than 2 probe-able pads: ${esc(r.untestableNets.slice(0, 6).join(', '))}${r.untestableNets.length > 6 ? '…' : ''}</div>` : '') +
        (r.partialNets.length ? `<div class="bad">${r.partialNets.length} nets only partly covered (pads too close together for both probes): ${esc(r.partialNets.slice(0, 6).join(', '))}</div>` : '') +
        (r.isoSkipped ? `<div class="bad">${r.isoSkipped} neighbour pairs could not be reached together</div>` : '');
      log(`Plan: ${plan.tests.length} tests, about ${mins.toFixed(1)} min.`, 'sys');
      renderResults();
      showFaults();
      updateButtons();
    }, 20);
  };

  // ---------- Run ----------
  async function start() {
    if (run.active) return;
    if (!plan) return;
    if (machine.kind === 'serial' && !machine.connected) { log('Connect to the machine first.', 'err'); return; }
    const o = opts();
    run.active = true; run.paused = false; run.index = -1;
    results = plan.tests.map(() => null);
    view.testedPads = new Map();
    renderResults();
    updateButtons();
    const t0 = performance.now();
    log(`Run started on the ${machine.kind === 'sim' ? 'simulator' : 'machine'}.`, 'sys');
    try {
      await machine.home();
      for (let i = 0; i < plan.tests.length; i++) {
        while (run.paused && run.active) await sleep(100);
        if (!run.active) break;
        run.index = i;
        view.current = i;
        markCurrent(i);
        const t = plan.tests[i];
        for (const [a, b] of t.path) await machine.go(a, b, o.speed);
        await machine.z(plan.contact);
        const m = await machine.meas();
        await machine.z(plan.travel);
        const pass = t.kind === 'cont' ? m.ohm <= o.contMax : m.ohm >= o.isoMin;
        results[i] = { ohm: m.ohm, pass };
        for (const p of [t.pa, t.pb]) if (view.testedPads.get(p) !== 'fail') view.testedPads.set(p, pass ? 'pass' : 'fail');
        updateRow(i);
        renderSummary();
      }
      if (run.active) await machine.home();
      log(`Run finished in ${((performance.now() - t0) / 1000).toFixed(1)} s (real time).`, 'sys');
    } catch (e) {
      log('Run stopped: ' + e.message, 'err');
    } finally {
      run.active = false;
      run.index = -1;
      markCurrent(-1);
      renderSummary();
      updateButtons();
    }
  }
  $('start').onclick = start;
  $('pause').onclick = () => { run.paused = !run.paused; $('pause').textContent = run.paused ? 'Resume' : 'Pause'; };
  $('stop').onclick = () => { run.active = false; run.paused = false; machine.stop(); };
  $('speedup').onchange = () => (sim.speedup = +$('speedup').value);
  sim.speedup = +$('speedup').value;

  // ---------- Results ----------
  const fmtOhm = (v) => (v === undefined ? '' : !isFinite(v) ? 'open' : v >= 1000 ? (v / 1000).toFixed(2) + ' kΩ' : v.toFixed(2) + ' Ω');

  function rowHtml(i) {
    const t = plan.tests[i], r = results[i];
    const net = t.kind === 'cont' ? esc(t.net) : `${esc(t.net)} ↔ ${esc(t.netB)}`;
    return `<td>${i + 1}</td><td>${t.kind === 'cont' ? 'Cont.' : 'Iso.'}</td><td class="net" title="${net}">${net}</td>` +
      `<td>${esc(padName(t.pa))} → ${esc(padName(t.pb))}</td><td>${r ? fmtOhm(r.ohm) : ''}</td>` +
      `<td>${r ? `<span class="badge ${r.pass ? 'pass' : 'fail'}">${r.pass ? 'PASS' : 'FAIL'}</span>` : ''}</td>`;
  }
  function renderResults() {
    const tb = $('results').tBodies[0];
    tb.innerHTML = '';
    if (!plan) { renderSummary(); return; }
    const failsOnly = $('fails-only').checked;
    plan.tests.forEach((t, i) => {
      if (failsOnly && !(results[i] && !results[i].pass)) return;
      const tr = document.createElement('tr');
      tr.dataset.i = i;
      tr.innerHTML = rowHtml(i);
      tb.appendChild(tr);
    });
    renderSummary();
  }
  function updateRow(i) {
    const tr = $('results').querySelector(`tr[data-i="${i}"]`);
    if ($('fails-only').checked && results[i] && !results[i].pass && !tr) return renderResults();
    if (tr) tr.innerHTML = rowHtml(i);
  }
  function markCurrent(i) {
    $('results').querySelectorAll('tr.cur').forEach((r) => r.classList.remove('cur'));
    const tr = $('results').querySelector(`tr[data-i="${i}"]`);
    if (tr) { tr.classList.add('cur'); tr.scrollIntoView({ block: 'nearest' }); }
  }
  $('results').addEventListener('click', (e) => {
    const tr = e.target.closest('tr[data-i]');
    if (!tr) return;
    $('results').querySelectorAll('tr.sel').forEach((r) => r.classList.remove('sel'));
    tr.classList.add('sel');
    view.highlight = +tr.dataset.i;
  });
  $('fails-only').onchange = renderResults;

  function renderSummary() {
    const el = $('summary');
    if (!plan) { el.innerHTML = board ? 'Build a plan to see the tests.' : 'Load a board to start.'; return; }
    const done = results.filter(Boolean), fails = done.filter((r) => !r.pass).length;
    const failing = [];
    plan.tests.forEach((t, i) => {
      const r = results[i];
      if (!r || r.pass) return;
      failing.push(t.kind === 'cont'
        ? `Open in ${esc(t.net)}: ${esc(padName(t.pa))} to ${esc(padName(t.pb))} measured ${fmtOhm(r.ohm)}`
        : `Short: ${esc(t.net)} to ${esc(t.netB)} measured ${fmtOhm(r.ohm)}`);
    });
    const state = run.active ? `Testing ${run.index + 1} of ${plan.tests.length}…` : done.length === plan.tests.length && done.length ? (fails ? 'Board FAILED' : 'Board PASSED') : `${plan.tests.length} tests ready`;
    el.innerHTML = `<div class="big ${!run.active && done.length === plan.tests.length && done.length ? (fails ? 'fail' : 'pass') : ''}">${state}</div>` +
      `${done.length} done · <span class="pass">${done.length - fails} pass</span> · <span class="fail">${fails} fail</span>` +
      (failing.length ? `<ul>${failing.slice(0, 12).map((f) => `<li>${f}</li>`).join('')}${failing.length > 12 ? `<li>…and ${failing.length - 12} more</li>` : ''}</ul>` : '');
    $('csv').disabled = !done.length;
  }

  $('csv').onclick = () => {
    const rows = [['n', 'test', 'net', 'net_b', 'pad_a', 'pad_b', 'a_x_mm', 'a_y_mm', 'b_x_mm', 'b_y_mm', 'ohm', 'result']];
    plan.tests.forEach((t, i) => {
      const r = results[i];
      rows.push([i + 1, t.kind === 'cont' ? 'continuity' : 'isolation', t.net, t.netB, padName(t.pa), padName(t.pb),
        t.a[0].toFixed(2), t.a[1].toFixed(2), t.b[0].toFixed(2), t.b[1].toFixed(2),
        r ? (isFinite(r.ohm) ? r.ohm.toFixed(3) : 'open') : '', r ? (r.pass ? 'PASS' : 'FAIL') : 'not run']);
    });
    const csv = rows.map((r) => r.map((v) => `"${String(v).replace(/"/g, '""')}"`).join(',')).join('\n');
    const a = document.createElement('a');
    a.href = URL.createObjectURL(new Blob([csv], { type: 'text/csv' }));
    a.download = `${board.name}-probe-results.csv`;
    a.click();
    URL.revokeObjectURL(a.href);
  };

  // ---------- Mode, connection, buttons ----------
  document.querySelectorAll('#mode button').forEach((b) => (b.onclick = () => {
    if (run.active) return;
    machine = b.dataset.mode === 'sim' ? sim : serial;
    document.querySelectorAll('#mode button').forEach((x) => x.classList.toggle('on', x === b));
    updateButtons();
  }));
  // Connection progress and errors show next to the button, not only in the Console tab.
  const connMsg = (text, isErr) => {
    $('conn-msg').hidden = !text;
    $('conn-msg').textContent = text || '';
    $('conn-msg').className = 'conn-msg' + (isErr ? ' err' : '');
  };
  serial.onProgress = (t) => connMsg(t);
  let connecting = false;
  $('connect').onclick = async () => {
    if (connecting) return;
    if (serial.connected) { await serial.disconnect(); connMsg(''); updateButtons(); return; }
    if (!('serial' in navigator)) { connMsg('This browser has no Web Serial: use Chrome or Edge.', true); return; }
    connecting = true;
    $('conn').textContent = 'Connecting…';
    $('conn').className = 'pill wait';
    connMsg('Choose "USB JTAG/serial debug unit" in the list.');
    try {
      await serial.connect();
      log('Connected to the tester.', 'sys');
      connMsg('');
    } catch (e) {
      if (e.name === 'NotFoundError') connMsg('No port chosen. If the list was empty, check the USB cable.', true);
      else { connMsg('Could not connect: ' + e.message, true); log('Could not connect: ' + e.message, 'err'); }
    }
    connecting = false;
    updateButtons();
  };
  serial.onChange = () => updateButtons();

  function updateButtons() {
    const isSim = machine.kind === 'sim';
    $('connect').hidden = isSim;
    $('conn').hidden = isSim;
    $('conn').textContent = serial.connected ? 'Connected' : 'Disconnected';
    $('conn').className = 'pill ' + (serial.connected ? 'on' : 'off');
    $('connect').textContent = serial.connected ? 'Disconnect' : 'Connect';
    $('connect').className = serial.connected ? '' : 'primary';
    $('build').disabled = !board || run.active;
    $('start').disabled = !plan || !plan.tests.length || run.active || (!isSim && !serial.connected);
    $('pause').disabled = !run.active;
    if (!run.active) $('pause').textContent = 'Pause';
    $('stop').disabled = !run.active;
    $('speedup-wrap').hidden = !isSim;
    $('faults-box').hidden = !isSim;
    $('fault-add').disabled = !board || run.active;
    $('fault-clear').disabled = !board || run.active;
    $('rot').disabled = $('offx').disabled = $('offy').disabled = run.active;
  }

  // ---------- Tabs ----------
  document.querySelectorAll('#tabs button').forEach((b) => (b.onclick = () => {
    document.querySelectorAll('#tabs button').forEach((x) => x.classList.toggle('on', x === b));
    document.querySelectorAll('.tab').forEach((t) => (t.hidden = t.id !== 'tab-' + b.dataset.tab));
  }));

  // ---------- Manual control ----------
  async function manual(fn) {
    if (run.active) { log('A run is in progress.', 'err'); return; }
    if (machine.kind === 'serial' && !serial.connected) { log('Connect to the machine first.', 'err'); return; }
    try { await fn(); } catch (e) { log(e.message, 'err'); }
  }
  async function moveTip(arm, target) {
    const o = opts();
    const travel = Math.max(0, Geo.contactDepth(o.thickness) - o.lift);
    if (machine.depth > travel + 0.01) await machine.z(travel);
    const fa = machine.tipA, fb = machine.tipB;
    if (!fa || !fb) throw new Error('Pose unknown: press Home first.');
    const ta = arm === 0 ? target : fa, tb = arm === 1 ? target : fb;
    const path = Board.planMoves(fa, fb, ta, tb);
    if (!path) throw new Error(`Probe ${'AB'[arm]} cannot reach (${target[0].toFixed(1)}, ${target[1].toFixed(1)}) without hitting the other arm.`);
    for (const [a, b] of path) await machine.go(a, b, o.speed);
  }
  view.onClick = (p, padIdx, e) => {
    if (!e.shiftKey && !e.altKey) return;
    const target = padIdx !== null && place ? place.toMachine(board.pads[padIdx].x, board.pads[padIdx].y) : p;
    manual(() => moveTip(e.shiftKey ? 0 : 1, target));
  };
  view.onHover = (padIdx, p) => {
    const h = $('hover');
    if (padIdx === null || !board) { h.hidden = true; return; }
    const pad = board.pads[padIdx];
    h.hidden = false;
    h.innerHTML = `${esc(padName(padIdx))} · ${esc(pad.netName || 'no net')}${pad.testable ? '' : ' · not probe-able'}<br><small>${pad.w.toFixed(2)} × ${pad.h.toFixed(2)} mm · machine (${p[0].toFixed(1)}, ${p[1].toFixed(1)})</small>`;
  };
  $('show-reach').onchange = (e) => (view.showReach = e.target.checked);

  document.querySelectorAll('#tab-machine [data-act]').forEach((b) => (b.onclick = () => {
    const act = b.dataset.act, o = opts();
    if (act === 'stop') { run.active = false; machine.stop(); return; }
    manual(async () => {
      if (act === 'home') await machine.home();
      else if (act === 'zup') await machine.z(0);
      else if (act === 'ztouch') await machine.z(Geo.contactDepth(o.thickness) + o.overtravel);
      else if (act === 'meas') { const m = await machine.meas(); $('meas-out').textContent = `${fmtOhm(m.ohm)}   (${m.mv} mV at the ADC)`; }
      else if (machine.kind !== 'serial') log('Calibration only applies to the real machine.', 'sys');
      else if (act === 'calA') await serial.cmd('CAL HOME A');
      else if (act === 'calB') await serial.cmd('CAL HOME B');
      else if (act === 'cal') await serial.cmd('CAL');
    });
  }));
  document.querySelectorAll('#tab-machine [data-step]').forEach((b) => (b.onclick = () => {
    if (machine.kind !== 'serial') return log('Z jog in steps is for the real machine. In the simulator use Z up / Z to board.', 'sys');
    manual(() => serial.cmd('STEP ' + b.dataset.step));
  }));
  // Raw servo sliders, for calibration.
  const serialSliders = [];
  ['A left', 'A right', 'B left', 'B right'].forEach((name, i) => {
    const row = document.createElement('div');
    row.className = 'servo';
    row.innerHTML = `<span>Servo ${i} <small>${name}</small></span><input type="range" min="600" max="2400" step="5" value="1500"><input type="number" min="600" max="2400" step="5" value="1500">`;
    $('servo-sliders').appendChild(row);
    const [range, numIn] = row.querySelectorAll('input');
    let timer = null;
    const send = (v) => {
      range.value = numIn.value = v;
      clearTimeout(timer);
      timer = setTimeout(() => { if (serial.connected && !run.active) serial.cmd(`SERVO ${i} ${v}`).catch((e) => log(e.message, 'err')); }, 80);
    };
    range.oninput = () => send(range.value);
    numIn.onchange = () => send(numIn.value);
    row.sync = (us) => { if (document.activeElement !== range && document.activeElement !== numIn && us) range.value = numIn.value = Math.round(us); };
    serialSliders.push(row);
  });

  // ---------- Animation loop ----------
  let last = performance.now();
  function frame(t) {
    sim.tick(Math.min(100, t - last));
    last = t;
    view.draw(machine);
    const fmt = (p) => (p ? `${p[0].toFixed(1)}, ${p[1].toFixed(1)}` : '?');
    $('readout').textContent = `A ${fmt(machine.tipA)} · B ${fmt(machine.tipB)} · Z ${machine.depth.toFixed(2)} mm${machine.busy ? ' · moving' : ''}`;
    if (machine === serial) serialSliders.forEach((r, i) => r.sync(serial.us[i]));
    requestAnimationFrame(frame);
  }
  requestAnimationFrame(frame);
  renderSummary();
  updateButtons();
  log('Load a board (or the demo), build a plan, then press Start. Simulation needs no hardware.', 'sys');
})();
