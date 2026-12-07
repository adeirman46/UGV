/* Pindad UGV ground control.
 * The look and the controls are the Pindad UGV - UAV cockpit's (Reverse-Engineer-Drone-SJRC-F22S2); the data is the
 * UGV's, straight from its DGX over rosbridge (ws://<vehicle>:9090):
 *   in   /ugv/drive/state (who drives, the Teensy)   /ugv/mission/status   /ugv/mission/geometry   camera images
 *   out  /ugv/drive/mode   /ugv/drive/sticks (the remote on the screen, 10 Hz in teleoperation, zeros included)
 *        /ugv/estop   /ugv/mission/command
 * In Qt (ugv_gcs.py) a WebChannel object "gcs" adds what a page cannot do: the 4G / Starlink switch (UDP) and a USB
 * gamepad or the RC transmitter itself. In a plain browser: index.html?host=100.65.48.79&port=9090.
 * No data = "-". */
'use strict';
(function () {
  const $ = (s, el) => (el || document).querySelector(s);
  const $$ = (s, el) => Array.from((el || document).querySelectorAll(s));
  const q = new URLSearchParams(location.search);
  const app = $('#app');
  const NO = '-';
  const store = {
    get(k, d) { try { const v = localStorage.getItem('ugv.' + k); return v == null ? d : JSON.parse(v); } catch (e) { return d; } },
    set(k, v) { try { localStorage.setItem('ugv.' + k, JSON.stringify(v)); } catch (e) { /* storage unavailable */ } }
  };
  const PINDAD = [-6.93503, 107.65045];   // PT Pindad, Bandung: where the map opens before there is a fix
  const cfg = {
    host: q.get('host') || store.get('host', ''), port: +(q.get('port') || store.get('port', 9090)),
    cam: store.get('cam', 'front'), topic: store.get('topic', '/ugv/cam/front/image_raw/compressed'),
    riskTopic: '/ugv/semantics/overlay/compressed', videoPath: q.get('videopath') || 'cctv',
    layer: store.get('layer', 'sat'), sticks: store.get('sticks', true), scale: store.get('scale', 0.6),
    mode: store.get('mode', 'teleop'), spacing: store.get('spacing', 10), fromVeh: store.get('fromVeh', true),
    panel: store.get('panel', 'open')
  };

  // ---------------- helpers ----------------
  const icon = id => `<svg class="i"><use href="#${id}"/></svg>`;
  const setText = (el, v) => { if (el && el.textContent !== v) el.textContent = v; };
  const setClass = (el, c, on) => { if (el) el.classList.toggle(c, !!on); };
  const isNum = v => typeof v === 'number' && isFinite(v);
  const fmtDist = m => !isNum(m) ? NO : m >= 1000 ? (m / 1000).toFixed(2) + ' km' : Math.round(m) + ' m';
  const CARD = ['N', 'NE', 'E', 'SE', 'S', 'SW', 'W', 'NW'];
  const now = () => performance.now();
  function haversine(a, b) {
    const r = 6371000, p1 = a[0] * Math.PI / 180, p2 = b[0] * Math.PI / 180;
    const dp = p2 - p1, dl = (b[1] - a[1]) * Math.PI / 180;
    const h = Math.sin(dp / 2) ** 2 + Math.cos(p1) * Math.cos(p2) * Math.sin(dl / 2) ** 2;
    return 2 * r * Math.atan2(Math.sqrt(h), Math.sqrt(1 - h));
  }
  const logLines = [];
  function log(msg) {
    const t = new Date().toTimeString().slice(0, 8);
    logLines.push(`${t}  ${msg}`);
    while (logLines.length > 300) logLines.shift();
    if ($('#settings').classList.contains('show')) { const b = $('#log'); b.textContent = logLines.join('\n'); b.scrollTop = b.scrollHeight; }
  }
  function toast(msg, kind, ms) {
    const box = $('#toasts');
    const t = document.createElement('div');
    t.className = 'toast ' + (kind || '');
    t.textContent = msg;
    box.appendChild(t);
    while (box.children.length > 3) box.firstChild.remove();
    const life = ms || Math.max(kind === 'bad' ? 4000 : 2400, Math.min(12000, msg.length * 65));
    setTimeout(() => { t.classList.add('out'); setTimeout(() => t.remove(), 300); }, life);
    log(msg);
  }

  // ---------------- rosbridge ----------------
  class RosBridge {
    constructor() { this.ws = null; this.url = ''; this.want = false; this.open = false; this.subs = new Map(); this.adv = new Set();
      this.calls = new Map(); this.n = 0; this.rx = 0; this.rtt = NaN; }
    connect(url) { this.url = url; this.want = true; this._open(); }
    _open() {
      if (this.ws) { try { this.ws.onclose = null; this.ws.close(); } catch (e) { /* closing */ } }
      let ws;
      try { ws = new WebSocket(this.url); } catch (e) { setTimeout(() => this.want && this._open(), 2000); return; }
      this.ws = ws;
      ws.onopen = () => { this.open = true; this.adv.clear(); for (const [t, s] of this.subs) this._sub(t, s); onLink(true); };
      ws.onclose = () => {
        const was = this.open;
        this.open = false;
        this.rtt = NaN;
        if (was) onLink(false);
        if (this.want && this.ws === ws) setTimeout(() => { if (this.want && this.ws === ws) this._open(); }, 2000);
      };
      ws.onmessage = e => {
        this.rx++;
        let m;
        try { m = JSON.parse(e.data); } catch (x) { return; }
        if (m.op === 'publish') { const s = this.subs.get(m.topic); if (s) s.cb(m.msg); }
        else if (m.op === 'service_response') { const c = this.calls.get(m.id); if (c) { this.calls.delete(m.id); c(m); } }
      };
    }
    close() { this.want = false; if (this.ws) { try { this.ws.close(); } catch (e) { /* closing */ } } }
    send(o) { if (this.open && this.ws && this.ws.readyState === 1) { this.ws.send(JSON.stringify(o)); return true; } return false; }
    subscribe(topic, type, cb, throttle) { const s = { type, cb, throttle: throttle || 0 }; this.subs.set(topic, s); this._sub(topic, s); }
    _sub(topic, s) { this.send({ op: 'subscribe', id: 'gcs:' + topic, topic, type: s.type, throttle_rate: s.throttle, queue_length: 1 }); }
    unsubscribe(topic) { if (this.subs.delete(topic)) this.send({ op: 'unsubscribe', id: 'gcs:' + topic, topic }); }
    publish(topic, type, msg) {
      if (!this.adv.has(topic) && this.send({ op: 'advertise', topic, type })) this.adv.add(topic);
      return this.send({ op: 'publish', topic, msg });
    }
    call(service, args, cb) {
      const id = 'c' + (++this.n);
      this.calls.set(id, cb);
      this.send({ op: 'call_service', id, service, args: args || {} });
      setTimeout(() => this.calls.delete(id), 5000);
    }
  }
  const rb = new RosBridge();
  const STR = 'std_msgs/msg/String';

  // ---------------- vehicle state ----------------
  let D = null, Dt = -1e9;          // /ugv/drive/state
  let M = null, Mt = -1e9;          // /ugv/mission/status
  let G = null;                     // /ugv/mission/geometry
  let requested = { mode: '', t: -1e9 };
  let estop = false, estopTimer = null;
  const seenEvents = new Set();
  let lastMissionMsg = '';
  const driveFresh = () => rb.open && D && now() - Dt < 2000;
  const missionFresh = () => rb.open && M && now() - Mt < 3000;
  const T = () => (driveFresh() && D.teensy) || {};

  function onLink(up) {
    if (up) {
      $('#connect').classList.remove('show');
      toast(`Connected to ${cfg.host}`, 'ok');
      if (estop) rb.publish('/ugv/estop', 'std_msgs/msg/Bool', { data: true });
    } else toast('Link to the vehicle lost: reconnecting…', 'bad');
  }
  function subscribeAll() {
    rb.subscribe('/ugv/drive/state', STR, m => {
      try { D = JSON.parse(m.data); Dt = now(); } catch (e) { return; }
      for (const e of D.events || []) {
        const k = e.t.toFixed(2) + e.text;
        if (!seenEvents.has(k)) { seenEvents.add(k); if (seenEvents.size > 1) toast(e.text, /refused|lost|silent|E-STOP|back to the remote/i.test(e.text) ? 'bad' : ''); }
      }
      if (requested.mode && (D.mode === requested.mode || now() - requested.t > 4000)) requested.mode = '';
    }, 200);
    rb.subscribe('/ugv/mission/status', STR, m => {
      try { M = JSON.parse(m.data); Mt = now(); } catch (e) { return; }
      if (M.message && M.message !== lastMissionMsg) { lastMissionMsg = M.message; if (!/m to go$/.test(M.message)) toast(M.message, /cannot|failed|stuck|refused/i.test(M.message) ? 'bad' : ''); }
    });
    rb.subscribe('/ugv/mission/geometry', STR, m => { try { G = JSON.parse(m.data); drawGeometry(); } catch (e) { /* bad message */ } });
    setCamera(cfg.cam);
  }
  function connect(host) {
    host = (host || '').trim();
    if (!host) { $('#connect').classList.add('show'); return; }
    cfg.host = host;
    store.set('host', host);
    if (qtb) qtb.saveHost(host);
    const hb = host.includes(':') && !host.startsWith('[') ? `[${host}]` : host;
    const url = `ws://${hb}:${cfg.port}`;
    setText($('#set-url'), url);
    $('#set-host').value = host; $('#cn-host').value = host;
    rb.close();
    rb.connect(url);
    subscribeAll();
    setTimeout(() => {
      if (!rb.open) {
        const n = $('#cn-note');
        n.textContent = `No answer from ${url}. Is autonomy.sh or mission.sh running on the vehicle, and is this machine on its Tailscale?`;
        n.classList.add('show');
      }
    }, 4000);
  }
  setInterval(() => { if (rb.open) { const t0 = now(); rb.call('/rosapi/get_time', {}, () => { rb.rtt = now() - t0; }); } }, 2000);

  // ---------------- commands ----------------
  function requestDrive(mode) {
    if (!rb.open) { toast('Not connected to the vehicle.', 'bad'); return false; }
    if (estop && mode !== 'RC') { toast('E-STOP is on: release it first.', 'bad'); return false; }
    requested = { mode, t: now() };
    rb.publish('/ugv/drive/mode', STR, { data: mode });
    return true;
  }
  function missionCmd(cmd, extra, quiet) {
    if (!rb.open) { if (!quiet) toast('Not connected to the vehicle.', 'bad'); return false; }
    rb.publish('/ugv/mission/command', STR, { data: JSON.stringify(Object.assign({ cmd }, extra || {})) });
    return true;
  }

  // ---------------- slide to confirm ----------------
  let confirmCb = null, drag = null, knobX = 0;
  const slider = $('#cf-slider'), knob = $('#cf-knob'), fill = $('#cf-fill');
  const maxX = () => slider.clientWidth - 44;
  function setKnob(x) { knobX = Math.max(0, Math.min(maxX(), x)); knob.style.transform = `translateX(${knobX}px)`; fill.style.width = (knobX + 44) + 'px'; }
  knob.addEventListener('pointerdown', e => { drag = { x: e.clientX - knobX }; slider.classList.remove('anim'); knob.setPointerCapture(e.pointerId); });
  knob.addEventListener('pointermove', e => { if (drag) setKnob(e.clientX - drag.x); });
  function endDrag() {
    if (!drag) return;
    drag = null;
    if (knobX >= maxX() - 6) { const cb = confirmCb; closeConfirm(); if (cb) cb(); }
    else { slider.classList.add('anim'); setKnob(0); }
  }
  knob.addEventListener('pointerup', endDrag);
  knob.addEventListener('pointercancel', endDrag);
  function confirmAction(o) {
    $('#cf-title').textContent = o.title;
    $('#cf-text').textContent = o.text;
    $('#cf-warn').textContent = o.warn || '';
    $('#cf-warn').hidden = !o.warn;
    const ic = $('#cf-icon');
    ic.className = 'cf-ic ' + (o.kind === 'ok' ? '' : o.kind);
    ic.innerHTML = icon(o.icon);
    slider.className = 'slider ' + (o.kind === 'ok' ? '' : o.kind);
    $('#cf-label').textContent = o.label || 'Slide to confirm';
    confirmCb = o.action;
    $('#confirm').classList.add('show');
    app.classList.add('confirming');
    requestAnimationFrame(() => setKnob(0));
  }
  function closeConfirm() { $('#confirm').classList.remove('show'); app.classList.remove('confirming'); confirmCb = null; }
  $('#cf-cancel').onclick = closeConfirm;

  // ---------------- e-stop ----------------
  function estopOn() {
    if (!estop) toast('E-STOP', 'bad');
    estop = true;
    setClass($('#btn-estop'), 'on', true);
    $('#btn-estop').textContent = 'E-STOP ON';
    rb.publish('/ugv/estop', 'std_msgs/msg/Bool', { data: true });
    clearInterval(estopTimer);
    estopTimer = setInterval(() => rb.publish('/ugv/estop', 'std_msgs/msg/Bool', { data: true }), 500);
    resetSticks();
    missionCmd('pause', null, true);
  }
  $('#btn-estop').onclick = () => {
    if (!estop) { estopOn(); return; }
    confirmAction({ title: 'Release the E-STOP?', icon: 'i-remote', kind: 'warn', label: 'Slide to release',
      text: 'The remote will have control. To drive from here, choose TELEOPERATION or AUTONOMOUS again.',
      action: () => {
        estop = false;
        clearInterval(estopTimer);
        setClass($('#btn-estop'), 'on', false);
        $('#btn-estop').textContent = 'E-STOP';
        rb.publish('/ugv/estop', 'std_msgs/msg/Bool', { data: false });
        toast('E-STOP released: the remote has control.', 'ok');
      } });
  };

  // ---------------- modes ----------------
  function setMode(m, send) {
    cfg.mode = m;
    store.set('mode', m);
    setClass(app, 'mode-teleop', m === 'teleop');
    setClass(app, 'mode-auto', m === 'auto');
    setMain(m === 'auto' ? 'map' : 'video');
    if (send) {
      if (requestDrive(m === 'auto' ? 'AUTO' : 'MANUAL'))
        toast(m === 'auto' ? 'Autonomous: the vehicle drives itself. Plan a route on the map.' : 'Teleoperation: gear 1 2 3 (D N R), W throttle, A D steer, Q E rotate.');
    }
    drawPlan();
    render();
  }
  // Changing mode or link asks first (slide to confirm): both decide who drives the vehicle.
  const MODE_NAME = { teleop: 'TELEOPERATION', auto: 'AUTONOMOUS' };
  function askMode(m) {
    const active = m === cfg.mode && driveFresh() && D.mode === (m === 'auto' ? 'AUTO' : 'MANUAL') && T().host;
    if (active) { toast(`Already in ${MODE_NAME[m]}.`); return; }
    const linked = rb.open;   // no vehicle: only the view changes
    confirmAction({ title: `Switch to ${MODE_NAME[m]}?`, icon: m === 'auto' ? 'i-route' : 'i-sticks', kind: 'warn', label: 'Slide to switch',
      text: (m === 'auto'
        ? 'The vehicle drives itself (AUTO): the map and the mission panel. The remote can take over at any time.'
        : 'This console drives (MANUAL), with the remote on the screen. The remote hands over only when it is on, gear N, sticks at rest; touching it takes control back.')
        + (linked ? '' : ' No vehicle link now: only the view changes.'),
      action: () => setMode(m, linked) });
  }
  $$('#mode button').forEach(b => { b.onclick = () => askMode(b.dataset.v); });
  // The link. 4G and Starlink are the vehicle's internet (gateway_switcher.py on the DGX): this console drives over it.
  // 2.4 GHz is the remote's own radio: the remote drives, the way sbus_to_uart passes it to the UGV, and the sticks on
  // the screen show it live. Lit: what the vehicle is driven over now. The green dot: its internet link.
  function setLink(v) {
    if (v === 'rf') {
      if (remoteDrives()) { toast('The remote already drives, over 2.4 GHz.'); return; }
      if (requestDrive('RC')) toast('2.4 GHz: the remote drives, over its own radio. Its sticks show here, live.');
      return;
    }
    const name = v === '4g' ? '4G' : 'Starlink';
    const take = () => {
      if (cfg.mode === 'teleop' && remoteDrives() && requestDrive('MANUAL'))
        toast(`Teleoperation over ${name}: the remote hands over once it is on, at N, sticks at rest.`);
    };
    if (store.get('net', '') === v) { take(); return; }
    if (!qtb) { toast('The 4G / Starlink switch needs the desktop app (ugv_gcs.py).', 'bad'); return; }
    if (!cfg.host) { toast('Connect to the vehicle first.', 'bad'); return; }
    qtb.gateway(cfg.host, v, r => {
      if (r) { toast(r, 'bad'); return; }
      store.set('net', v);
      toast(`Switching the vehicle's internet to ${name}…`);
      take();
      render();
    });
  }
  const LINK_NAME = { '4g': '4G', starlink: 'STARLINK', rf: '2.4 GHz' };
  function askLink(v) {
    const up = store.get('net', ''), lit = remoteDrives() ? 'rf' : up;
    if (v === lit) { toast(`Already on ${LINK_NAME[v]}.`); return; }
    if (v === up && cfg.mode === 'auto') { toast(`Already on ${LINK_NAME[v]}. Start or resume the mission to hand the drive back from the remote.`); return; }
    let text;
    if (v === 'rf') text = "The remote drives, over its own 2.4 GHz radio (as sbus_to_uart). This console stops driving; its sticks show the remote's, live.";
    else {
      text = v !== up ? `The vehicle's internet moves to ${LINK_NAME[v]}: the video and this link drop for a few seconds.` : `The vehicle stays on ${LINK_NAME[v]}.`;
      if (cfg.mode === 'teleop' && remoteDrives()) text += ' Then this console takes the drive back from the remote (once it is on, gear N, sticks at rest).';
    }
    confirmAction({ title: `Switch to ${LINK_NAME[v]}?`, icon: v === 'rf' ? 'i-rf' : v === '4g' ? 'i-cell' : 'i-sat', kind: 'warn',
      label: 'Slide to switch', text, action: () => setLink(v) });
  }
  $$('#net button').forEach(b => { b.onclick = () => askLink(b.dataset.v); });

  // who drives: the pill and its sheet
  function who() {
    if (!rb.open) return { text: 'No vehicle link', cls: 'bad', title: 'Not connected', why: cfg.host ? `Trying ${rb.url}…` : 'Set the vehicle address.' };
    if (!driveFresh()) return { text: 'Drive not running', cls: 'warn', title: 'No drive data', why: 'Start autonomy.sh or drive.sh on the vehicle.' };
    const t = D.teensy || {};
    if (D.estop) return { text: 'E-STOP', cls: 'bad', title: 'Emergency stop', why: 'Everything is stopped. Release the E-STOP, then choose a mode.' };
    if (!t.connected) return { text: 'No drive Teensy', cls: 'bad', title: 'Drive Teensy not found', why: 'The drive Teensy (UGV-DRIVE) is not on the DGX\'s USB.' };
    if (D.engaging) return { text: 'Handing over…', cls: 'warn', title: 'Asking the remote to hand over',
      why: t.ready && t.ready !== '-' ? `Waiting: ${t.ready_text || t.ready}.` : 'The remote must be on, gear switch at N, sticks at rest.' };
    if (t.host) {
      if (!t.armed) return { text: 'Arming…', cls: 'warn', title: 'Arming', why: 'Gear N and stop for 2 s, then it drives.' };
      const name = { MANUAL: 'Teleoperation', AUTO: 'Autonomous', HOLD: 'Holding' }[D.mode] || D.mode;
      return { text: name + (D.mode === 'MANUAL' ? ` · ${t.gear || NO}` : D.mode === 'AUTO' && missionFresh() ? ` · ${M.state.toLowerCase()}` : ''),
        cls: 'ok', title: `${name}: the DGX drives`, why: 'Touch any stick on the remote to take over at once.' };
    }
    return { text: 'Remote · 2.4 GHz', cls: '', title: 'The remote has control (2.4 GHz)',
      why: t.ready === '-' ? 'The remote is hands-off: TELEOPERATION or AUTONOMOUS can take over.' : t.ready_text ? `To hand over: ${t.ready_text}.` : '' };
  }
  $('#pill-state').onclick = () => $('#modesheet').classList.toggle('show');
  $('#ms-x').onclick = () => $('#modesheet').classList.remove('show');
  $('#ms-hold').onclick = () => { if (requestDrive('HOLD')) toast('Hold: the DGX holds the vehicle still.'); };
  $('#ms-rc').onclick = () => { if (requestDrive('RC')) toast('Control handed back to the remote.'); };
  $('#act-hold').onclick = $('#ms-hold').onclick;
  $('#act-rc').onclick = $('#ms-rc').onclick;

  // ---------------- autonomous actions ----------------
  function missionState() { return missionFresh() ? M.state : ''; }
  $('#act-start').onclick = () => {
    const st = missionState();
    if (st === 'RUNNING' || st === 'STARTING') { missionCmd('pause'); return; }
    if (st === 'PAUSED') { missionCmd('resume'); return; }
    startMission();
  };
  function startMission() {
    const st = missionState();
    if (!['READY', 'DONE', 'FAILED', 'PAUSED'].includes(st)) { toast(st ? 'Plan a route first (Plan route).' : 'No mission node on the vehicle.', 'bad'); return; }
    const p = M.progress || {};
    const warn = D && D.auto_ready === false ? 'AUTO is not available: ' + (D.auto_problems || []).join('; ') : '';
    confirmAction({ title: 'Start the mission?', icon: 'i-flag', kind: warn ? 'warn' : 'ok', label: 'Slide to start',
      text: `${fmtDist(p.total_m)}: ${fmtDist(p.road_m)} on roads, ${fmtDist(p.offroad_m)} off-road. The remote must be on and hands-off; touch a stick to take over.`,
      warn, action: () => { missionCmd('start'); toast('Starting the mission…'); } });
  }
  $('#act-home').onclick = () => {
    if (!missionFresh() || !M.home) { toast('No home yet (it is the first GPS fix).', 'bad'); return; }
    confirmAction({ title: 'Return home?', icon: 'i-home', kind: 'warn', label: 'Slide to go home',
      text: 'Back the way the vehicle came, along its trail, to the home point.', action: () => missionCmd('rth') });
  };
  $('#act-stop').onclick = () => { if (missionCmd('abort')) toast('Mission stopped: the vehicle holds.'); };

  // ---------------- the remote on the screen: the channels sbus_to_uart reads from the radio ----------------
  // Left gimbal: rotate, left / right only (CH4). Right gimbal: the throttle, up from the middle only, as on the remote
  // (CH2 in D and R; in N the same stick is the rotation speed, CH3), and steering (CH1). The gear switch SC (CH7):
  // D N R. They go to the vehicle as they are (/ugv/drive/sticks) and its Teensy treats them as the remote's: the
  // same limits, ramps and gear cut. While the remote itself drives (2.4 GHz), they show the remote's sticks, live.
  const stick = { l: [0, 0], r: [0, 0] };   // x, y in -1..1, y up
  const keys = new Set();
  let gear = 'N', pad = null, live = false;
  const GEARS = ['D', 'N', 'R'];
  const clamp1 = v => Math.max(-1, Math.min(1, +v || 0));
  const remoteDrives = () => driveFresh() && !!T().connected && !T().host;
  function knobAt(el, x, y) {
    const k = $('.knob', el), r = el.clientWidth / 2 - k.offsetWidth / 2;
    const tf = Math.abs(x) > 0.005 || Math.abs(y) > 0.005 ? `translate(${(clamp1(x) * r).toFixed(1)}px, ${(-clamp1(y) * r).toFixed(1)}px)` : '';
    if (k.style.transform !== tf) k.style.transform = tf;
  }
  function makeStick(el, key, opt) {
    let id = null, cx = 0, cy = 0, r = 1;
    function move(e) {
      let dx = e.clientX - cx, dy = opt.xOnly ? 0 : e.clientY - cy;
      if (opt.upOnly && dy > 0) dy = 0;          // the throttle: below the middle is "stop", as on the remote
      const d = Math.hypot(dx, dy);
      if (d > r) { dx *= r / d; dy *= r / d; }
      stick[key] = [dx / r, -dy / r];
      knobAt(el, stick[key][0], stick[key][1]);
    }
    el.addEventListener('pointerdown', e => {
      if (id !== null || live) return;
      if (!(driveFresh() && D.mode === 'MANUAL') && requested.mode !== 'MANUAL') toast('The vehicle is not in TELEOPERATION: choose it first.');
      id = e.pointerId;
      el.setPointerCapture(id);
      const b = el.getBoundingClientRect(), k = $('.knob', el);
      cx = b.left + b.width / 2; cy = b.top + b.height / 2; r = b.width / 2 - k.offsetWidth / 2;
      el.classList.add('active');
      move(e);
    });
    el.addEventListener('pointermove', e => { if (e.pointerId === id) move(e); });
    const end = e => { if (e.pointerId !== id) return; id = null; el.classList.remove('active'); stick[key] = [0, 0]; knobAt(el, 0, 0); };
    el.addEventListener('pointerup', end);
    el.addEventListener('pointercancel', end);
    el.addEventListener('lostpointercapture', end);
  }
  makeStick($('#stick-l'), 'l', { xOnly: true });
  makeStick($('#stick-r'), 'r', { upOnly: true });
  /** What the operator holds, -1..1, from the screen, else the keys, else a gamepad / the transmitter on USB. */
  function inputs() {
    const k = (a, b) => (keys.has(a) ? 1 : 0) - (keys.has(b) ? 1 : 0);
    const p = pad || { steer: 0, thr: 0, rotate: 0 };
    const pick = (...v) => v.find(x => Math.abs(x) > 0.02) || 0;
    return { steer: pick(stick.r[0], k('d', 'a'), p.steer), up: Math.max(0, pick(stick.r[1], keys.has('w') ? 1 : 0, p.thr)),
      rot: pick(stick.l[0], k('e', 'q'), p.rotate) };
  }
  /** The remote on the screen as the radio would carry it, in stick %: gear, throttle (D R), steering, rotation speed (N), rotate. */
  function sticksNow() {
    const i = inputs(), pct = v => Math.round(clamp1(v) * 100), up = i.up * cfg.scale;
    return { gear, thr: gear === 'N' ? 0 : pct(up), steer: pct(i.steer), speed: gear === 'N' ? pct(up) : 0, rotate: pct(i.rot) };
  }
  function setGear(g) {
    if (!GEARS.includes(g) || live || g === gear) return;
    if (inputs().up > 0.02) toast('Gear changed with the throttle up: the vehicle stops until the throttle is back at stop, as with the remote.');
    gear = g;
    $('#gear').dataset.g = g;
  }
  $$('#gear button').forEach(b => { b.onclick = () => setGear(b.dataset.g); });
  function resetSticks() {
    stick.l = [0, 0]; stick.r = [0, 0]; keys.clear();
    gear = 'N';
    if (!live) $('#gear').dataset.g = 'N';
    $$('.stick').forEach(el => knobAt(el, 0, 0));
  }
  // 10 Hz, zeros included, while the vehicle is (or was just asked to be) in teleoperation: silence = the operator is gone.
  setInterval(() => {
    const manual = (driveFresh() && D.mode === 'MANUAL') || requested.mode === 'MANUAL';
    if (!rb.open || !manual || estop) return;
    rb.publish('/ugv/drive/sticks', STR, { data: JSON.stringify(sticksNow()) });
  }, 100);
  const KEYS = { KeyW: 'w', ArrowUp: 'w', KeyA: 'a', ArrowLeft: 'a', KeyD: 'd', ArrowRight: 'd', KeyQ: 'q', KeyE: 'e' };
  const GEARKEY = { Digit1: 'D', Digit2: 'N', Digit3: 'R', Numpad1: 'D', Numpad2: 'N', Numpad3: 'R' };
  window.addEventListener('keydown', e => {
    if (e.target && e.target.tagName === 'INPUT') return;
    if (e.code === 'Space') { e.preventDefault(); estopOn(); return; }
    if (e.code === 'KeyC') { switchCamera(); return; }
    if (e.code === 'KeyM' && cfg.mode === 'auto') { setPanel(cfg.panel !== 'open'); return; }
    if (cfg.mode !== 'teleop') return;
    if (GEARKEY[e.code]) { setGear(GEARKEY[e.code]); return; }
    if (KEYS[e.code]) { keys.add(KEYS[e.code]); e.preventDefault(); }
  });
  window.addEventListener('keyup', e => { if (KEYS[e.code]) keys.delete(KEYS[e.code]); });
  window.addEventListener('blur', () => keys.clear());

  // ---------------- heading tape ----------------
  const PX_DEG = 2.3;
  (function buildTape() {
    let html = '';
    for (let a = -360; a <= 720; a += 10) {
      const deg = ((a % 360) + 360) % 360;
      html += `<i class="tk${deg % 30 === 0 ? ' mid' : ''}" style="left:${a * PX_DEG}px"></i>`;
      if (deg % 30 === 0) {
        const lab = { 0: 'N', 90: 'E', 180: 'S', 270: 'W' }[deg];
        html += `<span class="tl${lab ? ' cardinal' : ''}" style="left:${a * PX_DEG}px">${lab || deg}</span>`;
      }
    }
    $('#tape-strip').innerHTML = html;
  })();

  // ---------------- camera ----------------
  let lastFrame = -1e9, camTopic = '';
  function setCamera(src) {
    cfg.cam = src;
    store.set('cam', src);
    $$('#camtools button.lbl').forEach(b => setClass(b, 'active', b.dataset.v === src));
    $$('#set-cam button').forEach(b => setClass(b, 'on', b.dataset.v === src));
    if (camTopic) { rb.unsubscribe(camTopic); camTopic = ''; }
    const img = $('#video'), fr = $('#cctv');
    if (src === 'cctv') {
      img.removeAttribute('src');
      fr.hidden = false;
      const hb = cfg.host.includes(':') ? `[${cfg.host}]` : cfg.host;
      if (cfg.host) fr.src = `http://${hb}:8889/${cfg.videoPath}/`;
      return;
    }
    fr.hidden = true;
    fr.removeAttribute('src');
    camTopic = src === 'risk' ? cfg.riskTopic : cfg.topic;
    rb.subscribe(camTopic, 'sensor_msgs/msg/CompressedImage', m => {
      if (typeof m.data === 'string') { img.src = 'data:image/jpeg;base64,' + m.data; lastFrame = now(); }
    }, 100);
  }
  $$('#set-cam button').forEach(b => { b.onclick = () => setCamera(b.dataset.v); });
  // The camera buttons change the source only, wherever the camera is shown (big, or in the small window);
  // the small window is what swaps big and small.
  $$('#camtools button.lbl').forEach(b => { b.onclick = () => setCamera(b.dataset.v); });
  const CAMS = ['front', 'risk', 'cctv'], CAM_NAME = { front: 'Front camera', risk: 'Terrain risk (SAM 3.1)', cctv: 'CCTV' };
  function switchCamera() {
    const next = CAMS[(CAMS.indexOf(cfg.cam) + 1) % CAMS.length];
    setCamera(next);
    toast(CAM_NAME[next]);
  }
  $('#btn-camswitch').onclick = switchCamera;
  $('#set-topic').value = cfg.topic;
  $('#set-topic').addEventListener('change', e => { cfg.topic = e.target.value.trim() || cfg.topic; store.set('topic', cfg.topic); setCamera(cfg.cam); });

  // ---------------- map ----------------
  let map, layers, curLayer, vehMk, homeMk, subMk, trail, planLine, pathLine, follow = true, firstFix = true, fitted = false;
  let segLayer, wpLayer, ptMarkers = [];
  let main = 'video';
  function initMap() {
    map = L.map('map', { zoomControl: false, attributionControl: true, worldCopyJump: true, zoomSnap: 0.5 });
    layers = {
      sat: L.tileLayer('https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/{z}/{y}/{x}', { maxZoom: 20, maxNativeZoom: 19, attribution: 'Imagery &copy; Esri' }),
      street: L.tileLayer('https://tile.openstreetmap.org/{z}/{x}/{y}.png', { maxZoom: 20, maxNativeZoom: 19, attribution: '&copy; OpenStreetMap contributors' })
    };
    setLayer(cfg.layer);
    const v = store.get('view', null);
    map.setView(v ? [v.lat, v.lon] : PINDAD, v ? v.z : 17);
    vehMk = L.marker(PINDAD, { interactive: false, zIndexOffset: 1000,
      icon: L.divIcon({ className: 'mk-drone', html: '<svg viewBox="0 0 40 40"><use href="#i-arrow"/></svg>', iconSize: [36, 36], iconAnchor: [18, 18] }) });
    homeMk = L.marker(PINDAD, { interactive: false, icon: L.divIcon({ className: '', html: '<div class="mk-home">H</div>', iconSize: [24, 24], iconAnchor: [12, 12] }) });
    subMk = L.marker(PINDAD, { interactive: false, zIndexOffset: 900, icon: L.divIcon({ className: '', html: '<div class="mk-sub"></div>', iconSize: [26, 26], iconAnchor: [13, 13] }) });
    segLayer = L.layerGroup().addTo(map);
    wpLayer = L.layerGroup().addTo(map);
    trail = L.polyline([], { color: '#2ee6a6', weight: 3, opacity: 0.85 }).addTo(map);
    pathLine = L.polyline([], { color: '#c084fc', weight: 3, opacity: 0.95, dashArray: '6 6' }).addTo(map);
    planLine = L.polyline([], { color: '#ffffff', weight: 2.5, opacity: 0.9, dashArray: '7 7' }).addTo(map);
    L.control.scale({ imperial: false, position: 'bottomleft' }).addTo(map);
    map.on('click', e => { if (cfg.mode === 'auto' && main === 'map') addPoint(e.latlng); });
    map.on('dragstart', () => { follow = false; setClass($('#mt-follow'), 'active', false); });
    map.on('moveend', () => { const c = map.getCenter(); store.set('view', { lat: c.lat, lon: c.lng, z: map.getZoom() }); });
  }
  function setLayer(name) {
    if (!layers[name]) name = 'sat';
    if (curLayer) map.removeLayer(curLayer);
    curLayer = layers[name].addTo(map);
    curLayer.bringToBack();
    cfg.layer = name;
    store.set('layer', name);
    $$('#set-layer button').forEach(b => setClass(b, 'on', b.dataset.v === name));
  }
  const toggleLayer = () => setLayer(cfg.layer === 'sat' ? 'street' : 'sat');
  $('#mt-layer').onclick = toggleLayer; $('#pt-layer').onclick = toggleLayer;
  $$('#set-layer button').forEach(b => { b.onclick = () => setLayer(b.dataset.v); });
  $('#mt-follow').onclick = () => {
    follow = true;
    setClass($('#mt-follow'), 'active', true);
    const v = missionFresh() && M.vehicle;
    if (v && v.fix) map.setView([v.lat, v.lon], Math.max(map.getZoom(), 17)); else toast('No vehicle position yet.');
  };
  function fitRoute() {
    const pts = [];
    if (G && G.route) pts.push(...G.route);
    plan.forEach(p => pts.push(p));
    const v = missionFresh() && M.vehicle;
    if (v && v.fix) pts.push([v.lat, v.lon]);
    if (pts.length > 1) map.fitBounds(L.latLngBounds(pts), { padding: [60, 60], maxZoom: 18 });
    else toast('Nothing to show yet: add points on the map.');
  }
  $('#mt-fit').onclick = fitRoute; $('#pt-fit').onclick = fitRoute;

  /** The big view and the swap window: whichever is small is placed exactly over #pip. */
  function layout() {
    if (!map) return;
    const r = $('#pip').getBoundingClientRect();
    const mw = $('#mapwrap'), vw = $('#videowrap');
    const box = el => Object.assign(el.style, { left: r.left + 'px', top: r.top + 'px', width: r.width + 'px', height: r.height + 'px', right: 'auto', bottom: 'auto' });
    const full = el => Object.assign(el.style, { left: '0', top: '0', width: '100%', height: '100%', right: 'auto', bottom: 'auto' });
    if (main === 'video') { full(vw); vw.classList.remove('inpip'); box(mw); }
    else { full(mw); box(vw); vw.classList.add('inpip'); }
    map.invalidateSize({ pan: false });
  }
  window.addEventListener('resize', layout);
  function setMain(m) {
    main = m;
    setClass(app, 'main-map', m === 'map');
    setClass(app, 'main-video', m === 'video');
    $('#pip-tag').innerHTML = m === 'map' ? icon('i-video') + 'CAMERA' : icon('i-map') + 'MAP';
    requestAnimationFrame(layout);
  }
  $('#pip').onclick = () => setMain(main === 'video' ? 'map' : 'video');

  function drawGeometry() {
    if (!map || !G) return;
    segLayer.clearLayers();
    for (const s of G.segments || []) {
      if (!s.points || s.points.length < 2) continue;
      if (s.kind === 'offroad') L.polyline(s.points, { color: '#ffb547', weight: 4, opacity: 0.95, dashArray: '9 8' }).addTo(segLayer);
      else {
        L.polyline(s.points, { color: '#0b2540', weight: 8, opacity: 0.7 }).addTo(segLayer);
        L.polyline(s.points, { color: '#4da3ff', weight: 4.5, opacity: 1 }).addTo(segLayer);
      }
    }
    wpLayer.clearLayers();
    for (const w of G.waypoints || []) {
      const cls = { junction: 'mk-junction', turn: 'mk-turn', spacing: 'mk-dot', offroad: 'mk-turn' }[w.kind];
      if (cls) L.marker([w.lat, w.lon], { interactive: false, icon: L.divIcon({ className: '', html: `<div class="${cls}"></div>`, iconSize: [12, 12], iconAnchor: [6, 6] }) }).addTo(wpLayer);
    }
    pathLine.setLatLngs(G.path || []);
    trail.setLatLngs(G.trail || []);
    if (G.home) { homeMk.setLatLng(G.home); if (!map.hasLayer(homeMk)) homeMk.addTo(map); }
  }

  // ---------------- the mission plan (autonomous) ----------------
  let plan = store.get('plan', []);
  function savePlan() { store.set('plan', plan); }
  function addPoint(ll) {
    if (['RUNNING', 'STARTING'].includes(missionState())) { toast('A mission is running: stop it to change the route.', 'bad'); return; }
    plan.push([+ll.lat.toFixed(7), +ll.lng.toFixed(7)]);
    savePlan();
    drawPlan();
  }
  function drawPlan() {
    if (!map) return;
    ptMarkers.forEach(m => m.remove());
    ptMarkers = plan.map((p, i) => {
      const last = i === plan.length - 1;
      const mk = L.marker(p, { draggable: cfg.mode === 'auto', zIndexOffset: 800,
        icon: L.divIcon({ className: '', html: `<div class="mk-wp"><b>${last && plan.length > 1 ? 'G' : i + 1}</b></div>`, iconSize: [26, 26], iconAnchor: [13, 30] }) });
      mk.on('dragend', () => { const ll = mk.getLatLng(); plan[i] = [+ll.lat.toFixed(7), +ll.lng.toFixed(7)]; savePlan(); drawPlan(); });
      return mk.addTo(map);
    });
    updatePlanLine();
    const box = $('#wplist');
    if (!plan.length) { box.innerHTML = '<div class="wp-empty">Click the map to add the first point.</div>'; return; }
    let prev = null;
    const v = missionFresh() && M.vehicle;
    if (cfg.fromVeh && v && v.fix) prev = [v.lat, v.lon];
    box.innerHTML = plan.map((p, i) => {
      const d = prev ? fmtDist(haversine(prev, p)) : '';
      const label = i === 0 ? (prev ? `from the vehicle ${d}` : 'start') : `leg ${d}`;
      prev = p;
      return `<div class="wp"><span class="n">${i + 1}</span><span class="d">${label}</span><button data-i="${i}" title="Remove">${icon('i-close')}</button></div>`;
    }).join('');
    $$('#wplist button').forEach(b => { b.onclick = () => { plan.splice(+b.dataset.i, 1); savePlan(); drawPlan(); }; });
  }
  function updatePlanLine() {
    const v = missionFresh() && M.vehicle;
    const pts = (cfg.fromVeh && v && v.fix ? [[v.lat, v.lon]] : []).concat(plan);
    planLine.setLatLngs(G && G.route && G.route.length ? [] : pts);
  }
  $('#pt-undo').onclick = () => { plan.pop(); savePlan(); drawPlan(); };
  $('#pt-clear').onclick = () => { plan = []; savePlan(); drawPlan(); missionCmd('clear', null, true); };
  (function stepper() {
    const el = $('#p-spacing'), b = $('b', el);
    const set = v => { cfg.spacing = Math.max(5, Math.min(200, v)); store.set('spacing', cfg.spacing); b.textContent = cfg.spacing; };
    $$('button', el).forEach(btn => { btn.onclick = () => set(cfg.spacing + 5 * +btn.dataset.d); });
    set(cfg.spacing);
  })();
  const tgFrom = $('#p-fromveh');
  setClass(tgFrom, 'on', cfg.fromVeh);
  tgFrom.onclick = () => { cfg.fromVeh = !cfg.fromVeh; store.set('fromVeh', cfg.fromVeh); setClass(tgFrom, 'on', cfg.fromVeh); drawPlan(); };
  $('#p-plan').onclick = () => {
    if (plan.length < (cfg.fromVeh ? 1 : 2)) { toast(cfg.fromVeh ? 'Add at least one point on the map.' : 'Add a start and a goal on the map.', 'bad'); return; }
    if (missionCmd('plan', { waypoints: plan, spacing_m: cfg.spacing, from_vehicle: cfg.fromVeh })) { fitted = false; toast('Planning the route…'); }
  };
  $('#p-start').onclick = startMission;
  function setPanel(open) {
    cfg.panel = open ? 'open' : 'hidden';
    store.set('panel', cfg.panel);
    setClass(app, 'plan-hidden', !open);
    requestAnimationFrame(layout);
  }
  $('#p-hide').onclick = () => setPanel(false);
  $('#plan-tab').onclick = () => setPanel(true);

  // ---------------- settings & connection ----------------
  function openSettings() {
    $('#settings').classList.add('show'); $('#scrim').classList.add('show');
    const b = $('#log'); b.textContent = logLines.join('\n'); b.scrollTop = b.scrollHeight;
  }
  function closeSettings() { $('#settings').classList.remove('show'); $('#scrim').classList.remove('show'); }
  $('#btn-settings').onclick = openSettings; $('#set-close').onclick = closeSettings; $('#scrim').onclick = closeSettings;
  $('#set-connect').onclick = () => connect($('#set-host').value);
  $('#cn-connect').onclick = () => connect($('#cn-host').value);
  $('#cn-host').addEventListener('keydown', e => { if (e.key === 'Enter') connect(e.target.value); });
  $('#set-host').addEventListener('keydown', e => { if (e.key === 'Enter') connect(e.target.value); });
  $('#cn-skip').onclick = () => $('#connect').classList.remove('show');
  const tgSticks = $('[data-key=sticks]');
  setClass(tgSticks, 'on', cfg.sticks); setClass(app, 'sticks-on', cfg.sticks);
  tgSticks.onclick = () => { cfg.sticks = !cfg.sticks; store.set('sticks', cfg.sticks); setClass(tgSticks, 'on', cfg.sticks); setClass(app, 'sticks-on', cfg.sticks); };
  $$('#set-scale button').forEach(b => {
    setClass(b, 'on', +b.dataset.v === cfg.scale);
    b.onclick = () => { cfg.scale = +b.dataset.v; store.set('scale', cfg.scale); $$('#set-scale button').forEach(x => setClass(x, 'on', x === b)); };
  });

  // ---------------- render, 5 times a second ----------------
  function render() {
    const w = who();
    setText($('#state-text'), w.text);
    $('#state-dot').className = 'dot ' + w.cls;
    setText($('#ms-title'), w.title);
    setText($('#ms-text'), w.why);
    const t = T();
    setText($('#ms-teensy'), driveFresh() ? (t.connected ? `${(t.st || NO).toLowerCase()}${t.armed ? ', gear ' + (t.gear || NO) : ''}` : 'not found') : NO);
    setText($('#ms-radio'), driveFresh() && t.connected ? (t.rx ? 'up' : 'LOST') : NO);
    setText($('#ms-cap'), driveFresh() && t.connected ? `remote ${t.lim}% · DGX ${t.hlim}% · steering ${t.hsteer}%` : NO);
    setText($('#ms-auto'), driveFresh() ? (D.auto_ready ? 'ready' : (D.auto_problems || []).join('; ') || NO) : NO);
    setText($('#ms-mission'), missionFresh() ? `${M.state.toLowerCase()} · ${M.message}` : NO);

    // mode switch: the layout chosen here; "pending" while the vehicle has not taken it yet
    $$('#mode button').forEach(b => {
      const on = b.dataset.v === cfg.mode;
      const want = b.dataset.v === 'auto' ? 'AUTO' : 'MANUAL';
      setClass(b, 'on', on && driveFresh() && D.mode === want && t.host);
      setClass(b, 'pending', on && !(driveFresh() && D.mode === want && t.host));
    });

    // top-right telemetry: fixed widths, "-" without data
    const v = missionFresh() ? M.vehicle || {} : {};
    const acc = v.fix && isNum(v.hacc) ? v.hacc : null;
    setText($('#v-gps'), acc == null ? NO : acc.toFixed(1));
    $('#st-gps').className = 'stat ' + (!missionFresh() ? '' : !v.fix ? 'bad' : acc != null && acc < 3 ? 'ok' : 'warn');
    let spd = isNum(v.speed) ? v.speed : null;
    if (spd == null && driveFresh() && D.odom && isNum(D.odom.v)) spd = D.odom.v;
    setText($('#v-speed'), spd == null ? NO : Math.abs(spd * 3.6).toFixed(1));
    setText($('#v-link'), rb.open && isNum(rb.rtt) ? String(Math.round(rb.rtt)) : NO);
    $('#st-link').className = 'stat ' + (!rb.open ? 'bad' : isNum(rb.rtt) ? (rb.rtt < 300 ? 'ok' : 'warn') : '');
    setText($('#v-time'), new Date().toTimeString().slice(0, 5));

    // heading tape
    const hd = isNum(v.heading) ? ((v.heading % 360) + 360) % 360 : null;
    $('#tape-strip').style.transform = `translateX(${-(hd || 0) * PX_DEG}px)`;
    setText($('#tape-box'), hd == null ? NO : String(Math.round(hd) % 360).padStart(3, '0') + '° ' + CARD[Math.round(hd / 45) % 8]);

    // bottom readouts
    const s = driveFresh() && t.host ? D.sent || {} : {};
    const p = missionFresh() ? M.progress || {} : {};
    const tele = (n, label, val, unit) => { setText($(`#t${n}-l`), label); setText($(`#t${n}`), val); setText($(`#t${n}-u`), val === NO ? '' : unit); };
    if (cfg.mode === 'teleop') {
      // what goes to the UGV's sticks: this console's (sent), or the remote's own while it drives
      const src = driveFresh() && t.host ? s : remoteDrives() && t.remote ? t.remote : null;
      const g = src && src.gear ? src.gear : driveFresh() && t.gear && t.gear !== '-' ? t.gear : NO;
      const piv = g === 'N';
      tele(1, 'GEAR', g, '');
      tele(2, piv ? 'PIVOT SPEED' : 'THROTTLE', src && isNum(src.thr) ? String(Math.max(0, piv ? src.speed : src.thr)) : NO, '%');
      tele(3, piv ? 'ROTATE' : 'STEER', src && isNum(src.steer) ? String(piv ? src.rotate : src.steer) : NO, '%');
      tele(4, 'SPEED CAP', driveFresh() && t.connected && isNum(t.hlim) ? String(t.host ? t.hlim : t.lim) : NO, '%');
    } else {
      const run = ['RUNNING', 'PAUSED'].includes(missionState());
      const rem = run && isNum(p.remaining_m) ? p.remaining_m : null;
      tele(1, 'TO GO', rem == null ? NO : rem >= 1000 ? (rem / 1000).toFixed(2) : String(Math.round(rem)), rem != null && rem >= 1000 ? 'km' : 'm');
      tele(2, 'WAYPOINT', run && p.wp_total ? `${p.wp_next}/${p.wp_total}` : NO, '');
      tele(3, 'ON', run ? ({ road: 'ROAD', offroad: 'OFF-ROAD', trail: 'TRAIL' }[p.segment_kind] || NO) : NO, '');
      const eta = rem != null && spd != null && Math.abs(spd) > 0.2 ? rem / Math.abs(spd) : null;
      tele(4, 'ETA', eta == null ? NO : `${Math.floor(eta / 60)}:${String(Math.round(eta % 60)).padStart(2, '0')}`, '');
    }
    // the remote on the screen: this console's, or (the remote driving, 2.4 GHz) the remote's own, live
    const manualOk = driveFresh() && D.mode === 'MANUAL' && t.host && !estop;
    live = cfg.mode === 'teleop' && remoteDrives();
    setClass(app, 'rc-live', live);
    $$('.stick, #gear').forEach(el => setClass(el, 'off', !manualOk && !live));
    const rc = live ? t.remote : null;
    if (live) {
      knobAt($('#stick-l'), rc ? rc.rotate / 100 : 0, 0);
      knobAt($('#stick-r'), rc ? rc.steer / 100 : 0, rc ? (rc.gear === 'N' ? rc.speed : rc.thr) / 100 : 0);
      $('#gear').dataset.g = rc ? rc.gear : '';
    } else {
      const i = inputs();
      if (!$('#stick-l').classList.contains('active')) knobAt($('#stick-l'), i.rot, 0);
      if (!$('#stick-r').classList.contains('active')) knobAt($('#stick-r'), i.steer, i.up);
      $('#gear').dataset.g = gear;
    }
    const g = $('#gear').dataset.g;
    setText($('#sr-name'), g === 'N' ? 'PIVOT · STEER' : 'THROTTLE · STEER');
    setText($('#sr-ch'), g === 'N' ? 'CH3 CH1' : 'CH2 CH1');
    setText($('#sr-top'), g === 'N' ? 'PIVOT' : g === 'R' ? 'BACK' : 'FWD');

    // the link: lit = what the vehicle is driven over now; the dot = its internet link
    const up = store.get('net', ''), rd = remoteDrives();
    $$('#net button').forEach(b => {
      setClass(b, 'on', b.dataset.v === 'rf' ? rd : !rd && b.dataset.v === up);
      setClass(b, 'uplink', b.dataset.v === up);
    });

    // left actions (autonomous)
    const st = missionState();
    const a = $('#act-start');
    const startKey = ['RUNNING', 'STARTING'].includes(st) ? 'pause' : st === 'PAUSED' ? 'resume' : 'start';
    if (a.dataset.k !== startKey) {
      a.dataset.k = startKey;
      a.className = 'act ' + (startKey === 'pause' ? 'amber' : 'primary');
      a.innerHTML = `<div class="c">${icon(startKey === 'pause' ? 'i-stop' : 'i-play')}</div><span>${{ start: 'Start', pause: 'Pause', resume: 'Resume' }[startKey]}</span>`;
    }
    setClass(a, 'off', !(startKey !== 'start' || ['READY', 'DONE', 'FAILED'].includes(st)));
    setClass($('#act-home'), 'off', !(missionFresh() && M.home));
    setClass($('#act-stop'), 'off', !['RUNNING', 'PAUSED', 'STARTING', 'READY'].includes(st));
    setClass($('#act-hold'), 'off', !driveFresh());
    setClass($('#act-rc'), 'off', !driveFresh());

    // the mission panel
    const ps = $('#p-state');
    setText(ps, st || NO);
    ps.className = 'pstate ' + ({ RUNNING: 'ok', DONE: 'ok', READY: 'ok', PAUSED: 'warn', PLANNING: 'warn', STARTING: 'warn', FAILED: 'bad' }[st] || '');
    setText($('#p-sum'), st && st !== 'IDLE' && isNum(p.total_m) && p.total_m > 0
      ? `${fmtDist(p.total_m)} · road ${fmtDist(p.road_m)} · off-road ${fmtDist(p.offroad_m)} · ${p.wp_total} waypoints` : NO);
    const box = $('#p-status');
    const msg = missionFresh() ? M.message : (rb.open ? 'No mission node on the vehicle (mission.sh / autonomy.sh).' : '');
    setText($('#p-msg'), msg || '');
    setClass(box, 'show', !!msg);
    setClass(box, 'bad', /cannot|failed|stuck|no way|refused|No mission node/i.test(msg || ''));
    setClass(box, 'ok', st === 'DONE' || st === 'READY');
    const run = ['RUNNING', 'PAUSED'].includes(st) && isNum(p.remaining_m) && p.total_m;
    $('#p-bar').style.display = run ? '' : 'none';
    $('#p-bar i').style.width = run ? Math.max(0, Math.min(100, 100 * (1 - p.remaining_m / p.total_m))) + '%' : '0';
    setClass($('#p-start'), 'off', !['READY', 'DONE', 'FAILED', 'PAUSED'].includes(st));
    const pt = $('#pt-state');
    setText(pt, st || NO);
    pt.className = ps.className;
    setClass($('#p-plan'), 'off', ['RUNNING', 'STARTING', 'PLANNING'].includes(st) || !rb.open);

    // warnings under the tape
    const warns = [];
    if (driveFresh() && !t.connected) warns.push(['bad', 'Drive Teensy not on USB']);
    if (driveFresh() && t.connected && !t.rx) warns.push(['bad', 'Remote radio lost']);
    if (driveFresh() && t.st === 'GEARCUT') warns.push(['', 'Gear changed with the throttle up: throttle back to stop']);
    if (live && !t.remote && t.rx) warns.push(['', 'The drive Teensy does not report the remote\'s sticks (older firmware)']);
    if (missionFresh() && !v.fix) warns.push(['', 'No GNSS fix']);
    if (cfg.mode === 'auto' && driveFresh() && D.auto_ready === false) warns.push(['', 'AUTO not calibrated']);
    const wk = warns.map(x => x.join(':')).join('|');
    if (wk !== render.wk) {
      render.wk = wk;
      $('#warnings').innerHTML = warns.map(([k, txt]) => `<div class="chip ${k}">${icon('i-warn')}${txt}</div>`).join('');
    }

    // the map: vehicle, sub-goal
    if (map) {
      if (v.fix) {
        const ll = [v.lat, v.lon];
        if (!map.hasLayer(vehMk)) vehMk.addTo(map);
        vehMk.setLatLng(ll);
        const el = vehMk.getElement(), svg = el && el.querySelector('svg');
        if (svg) svg.style.transform = `rotate(${hd || 0}deg)`;
        if (firstFix) { map.setView(ll, Math.max(map.getZoom(), 17), { animate: false }); firstFix = false; }
        else if (follow && !(cfg.mode === 'auto' && main === 'map' && plan.length)) map.panTo(ll, { animate: false });
      } else if (map.hasLayer(vehMk)) vehMk.remove();
      const sg = missionFresh() && M.subgoal;
      if (sg) { subMk.setLatLng(sg); if (!map.hasLayer(subMk)) subMk.addTo(map); } else if (map.hasLayer(subMk)) subMk.remove();
      updatePlanLine();
      if (G && G.route && G.route.length && st === 'READY' && !fitted) { fitted = true; fitRoute(); }
    }
    // the camera: "No video" when frames stop
    const videoLive = cfg.cam === 'cctv' ? !!$('#cctv').src : now() - lastFrame < 2000;
    $('#novideo').style.display = videoLive ? 'none' : '';
    const camName = { front: 'FRONT CAMERA', risk: 'TERRAIN RISK', cctv: 'CCTV' }[cfg.cam] || 'CAMERA';
    setText($('#nv-text'), rb.open ? `${camName} · NO SIGNAL` : 'NO VIDEO');
    setText($('#nv-sub'), !rb.open ? (cfg.host ? `no link to ${cfg.host}` : 'not connected') : cfg.cam === 'cctv' ? `MediaMTX :8889/${cfg.videoPath}` : camTopic);
  }

  // ---------------- start ----------------
  let qtb = null;
  function start(c) {
    if (c) {
      if (c.host) cfg.host = c.host;
      if (c.port) cfg.port = c.port;
      if (c.camera_topic) { cfg.topic = c.camera_topic; $('#set-topic').value = cfg.topic; }
      if (c.video_path) cfg.videoPath = c.video_path;
      if (c.mode === 'teleop' || c.mode === 'auto') cfg.mode = c.mode;
    }
    initMap();
    setClass(app, 'plan-hidden', cfg.panel === 'hidden');
    setMode(cfg.mode, false);
    setCamera(cfg.cam);
    drawPlan();
    $('#set-host').value = cfg.host; $('#cn-host').value = cfg.host;
    if (cfg.host && (!c || c.connect !== false)) connect(cfg.host); else $('#connect').classList.add('show');
    setInterval(render, 200);
    render();
  }
  // ugv_gcs.py: {"steer", "thr", "rotate"} -1..1 (thr: the throttle stick, up = +), "gear" D N R (a transmitter's
  // switch), "shift" up / down (a gamepad's D-pad), "gone" (unplugged). Held until the next change: the joystick API
  // only speaks when something moves.
  window.gcsPad = js => {
    let p;
    try { p = JSON.parse(js); } catch (e) { return; }
    if (p.gone) { pad = null; return; }
    pad = { steer: clamp1(p.steer), thr: clamp1(p.thr), rotate: clamp1(p.rotate) };
    if (GEARS.includes(p.gear)) setGear(p.gear);
    if (p.shift) setGear(GEARS[Math.max(0, Math.min(2, GEARS.indexOf(gear) + (p.shift === 'up' ? -1 : 1)))]);
  };
  if (window.qt && window.qt.webChannelTransport && window.QWebChannel) {
    new QWebChannel(window.qt.webChannelTransport, ch => {
      qtb = ch.objects.gcs;
      qtb.pad.connect(js => window.gcsPad(js));
      qtb.config(js => { let c = {}; try { c = JSON.parse(js); } catch (e) { /* defaults */ } start(c); });
    });
  } else start(null);
})();
