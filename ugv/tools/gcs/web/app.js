/* Pindad UGV ground control.
 * The look and the controls are the Pindad UGV - UAV cockpit's (Reverse-Engineer-Drone-SJRC-F22S2); the data is the
 * UGV's, straight from its DGX over rosbridge (ws://<vehicle>:9090):
 *   in   /ugv/drive/state (who drives, the Teensy)   /ugv/mission/status   /ugv/mission/geometry   camera images
 *        /ugv/vehicle/status (the UGV's own dashboard over RS485: speed, gear, battery, mileage, lock)
 *        /ugv/cam/zoom/ptz/state (the zoom camera's lens, while it is shown)
 *   out  /ugv/drive/mode   /ugv/drive/sticks (the remote on the screen, 10 Hz in teleoperation, zeros included)
 *        /ugv/estop (sent until the vehicle has it, then the console follows the vehicle's E-STOP)
 *        /ugv/drive/driver (D / S: this console asks to be the driver, says it is there, lets go; only the driver
 *        sends anything that moves the vehicle)   /ugv/mission/command   /ugv/cam/zoom/ptz/command (zoom and focus, while held)
 *        /ugv/horn (std_msgs/Bool: true every 0.2 s while both horn buttons are held, false at the release)
 *        /ugv/override/event (the operator taking the sticks from AUTO: start, why, end; override_recorder_node.py
 *        keeps each one with what the autonomy saw and planned, and what the operator drove instead)
 * DRONE (drone.js): the drones, from the DGX's drone link (scripts/run/module/drone_link.sh, ws://<vehicle>:9092):
 *        the sticks fly the drone picked, the UGV is not driven meanwhile (HOLD if this console drove it).
 * In Qt (ugv_gcs.py) a WebChannel object "gcs" adds what a page cannot do: the 4G / Starlink switch and its state
 * (UDP 5005, gateway_switcher.py) and a USB gamepad or the RC transmitter itself. In a plain browser: index.html?host=100.65.48.79&port=9090.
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
  // The APK (ugv/tools/android/build_gcs_apk.py): this page in a Capacitor WebView, served as http://localhost/.
  const IN_APK = !!window.Capacitor || (location.hostname === 'localhost' && /Android/i.test(navigator.userAgent));
  const PINDAD = [-6.93503, 107.65045];   // PT Pindad, Bandung: where the map opens before there is a fix
  const cfg = {
    // ?host=, the last one used, or (served by gcs_phone.sh to a phone's browser) the machine the page came from
    host: q.get('host') || store.get('host', '') || (IN_APK ? '100.65.48.79'          // the APK: the DGX on Tailscale
      : /^https?:$/.test(location.protocol) ? location.hostname : ''),
    port: +(q.get('port') || store.get('port', 9090)),
    cam: store.get('cam', 'front'), topic: store.get('topic', '/ugv/cam/front/image_raw/compressed'),
    riskTopic: '/ugv/semantics/overlay/compressed',
    layer: store.get('layer', 'sat'), sticks: store.get('sticks', true), rtc: store.get('rtc', true),
    // Throttle scale: full stick = full throttle / pivot power (2026-12-22: was 60 %, under the firmware's 30 %: the
    // pivot stalled). Its own key, so a phone that kept the old 60 % starts at 100 % once; Settings can lower it.
    scale: store.get('thrScale', 1),
    camwin: Math.max(1, Math.min(3, +store.get('camwin', 1) || 1)),   // camera windows: 1 big; 2, 3: + small ones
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

  // hooks: the drone module (drone.js) hears about these
  const hooks = { settings: [], host: [] };
  const DR = () => window.DRONE && window.DRONE.render ? window.DRONE : null;

  // ---------------- multitouch (phones, tablets) ----------------
  // Chrome and the Android WebView make no click of a tap while another finger is down: a thumb on a stick left the
  // gear switch, the E-STOP and every other button dead (2026-12-15). So here a tap is the button's click for every
  // finger: down and up on the same button, moved less than TAP_SLOP. The browser's own click that may follow (a lone
  // finger) is dropped. Buttons marked data-press act at the touch itself, as a switch does: not here.
  const TAP_SLOP = 18;
  const touchTaps = new Map();
  let tapDone = { el: null, t: -1e9 };
  const tappable = t => t && t.closest ? t.closest('button:not([data-press]), #pip, #pip2') : null;
  document.addEventListener('pointerdown', e => {
    if (e.pointerType !== 'touch') return;
    const el = tappable(e.target);
    if (el) touchTaps.set(e.pointerId, { el, x: e.clientX, y: e.clientY });
  }, true);
  document.addEventListener('pointerup', e => {
    const t = touchTaps.get(e.pointerId);
    if (!t) return;
    touchTaps.delete(e.pointerId);
    if (t.el.disabled || Math.hypot(e.clientX - t.x, e.clientY - t.y) > TAP_SLOP) return;
    tapDone = { el: t.el, t: performance.now(), x: e.clientX, y: e.clientY };
    t.el.dispatchEvent(new MouseEvent('click', { bubbles: true, cancelable: true, view: window, clientX: e.clientX, clientY: e.clientY }));
  }, true);
  document.addEventListener('pointercancel', e => touchTaps.delete(e.pointerId), true);
  // The browser's own click after a tap made here: dropped on that button, and on whatever the tap opened under the
  // finger. A quick tap on Settings opened the drawer, and this click then landed on its scrim and closed it again
  // (2026-12-15: "settings opens only with a long press": a long press makes no click).
  document.addEventListener('click', e => {
    if (e.isTrusted && tapDone.el && performance.now() - tapDone.t < 800 &&
        (tapDone.el.contains(e.target) || Math.hypot(e.clientX - tapDone.x, e.clientY - tapDone.y) <= 2 * TAP_SLOP)) {
      e.stopPropagation(); e.preventDefault(); tapDone.el = null;
    }
  }, true);
  // a long press is not "save image" / a text selection on the console
  document.addEventListener('contextmenu', e => { if (!(e.target && e.target.tagName === 'INPUT')) e.preventDefault(); });
  /** Act at the press itself (pointerdown), whatever the other fingers do; the keyboard's Enter on it too. */
  function onPress(el, fn) {
    el.dataset.press = '';
    el.addEventListener('pointerdown', e => { if (e.button > 0) return; e.preventDefault(); fn(e); });
    el.addEventListener('click', e => { if (e.detail === 0) fn(e); });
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
    advertise(topic, type) { if (!this.adv.has(topic) && this.send({ op: 'advertise', topic, type })) this.adv.add(topic); }
    publish(topic, type, msg) {
      this.advertise(topic, type);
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
  let V = null, Vt = -1e9;          // /ugv/vehicle/status: the UGV's dashboard (RS485)
  let NET = null, NETt = -1e9;      // the gateway switcher's last answer
  let requested = { mode: '', t: -1e9 };
  let estop = false, estopTimer = null;
  const seenEvents = new Set();
  let lastMissionMsg = '', lastBusSaid = '';
  const driveFresh = () => rb.open && D && now() - Dt < 2000;
  const missionFresh = () => rb.open && M && now() - Mt < 3000;
  const busFresh = () => rb.open && V && now() - Vt < 3000;
  const busOk = () => busFresh() && ['ok', 'replay', 'starting'].includes(V.bus);
  const netFresh = () => NET && now() - NETt < 9000;
  const uplink = () => netFresh() && NET.provider ? NET.provider : store.get('net', '');
  const T = () => (driveFresh() && D.teensy) || {};

  function onLink(up) {
    if (up) {
      $('#connect').classList.remove('show');
      toast(`Connected to ${cfg.host}`, 'ok');
      if (estop && !estopAck) rb.publish('/ugv/estop', 'std_msgs/msg/Bool', { data: true });
      if (!rtc && rtcWanted(cfg.cam)) setCamera(cfg.cam);   // the camera was chosen before the link: H.264 now
      rearApply();
      // advertised before the first press: what a new publisher sends before the vehicle has matched it is lost
      rb.advertise('/ugv/horn', 'std_msgs/msg/Bool');
      rb.advertise('/ugv/override/event', STR);
      rb.advertise(DRIVER, STR);
      rb.advertise('/ugv/fcu/mag_cal_yaw', 'std_msgs/msg/Float64');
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
    // the vehicle kept an override (override_recorder_node.py): say where, so the operator knows it is there
    rb.subscribe('/ugv/override/saved', STR, m => {
      let o = {};
      try { o = JSON.parse(m.data); } catch (e) { return; }
      toast(`Override kept on the vehicle: outputs/overrides/${o.folder || ''}${o.reason_text ? ` (${o.reason_text})` : ''}`, 'ok');
    });
    // the other consoles' claims and beats: who is the driver while the drive node keeps no lock (an older one)
    rb.subscribe(DRIVER, STR, m => {
      let o = {};
      try { o = JSON.parse(m.data); } catch (e) { return; }
      if (!o.id || o.id === CID) return;
      if (o.op === 'release') { if (peer.id === o.id) peer = { id: '', name: '', at: -1e9 }; return; }
      if (peer.id && peer.id !== o.id && now() - peer.at < DRIVER_GONE) return;     // the first one keeps it
      peer = { id: String(o.id), name: String(o.name || 'another console').slice(0, 40), at: now() };
    });
    rb.subscribe('/ugv/mission/geometry', STR, m => { try { G = JSON.parse(m.data); drawGeometry(); } catch (e) { /* bad message */ } });
    rb.subscribe('/ugv/vehicle/status', STR, m => {
      try { V = JSON.parse(m.data); Vt = now(); } catch (e) { return; }
      const said = V.error || (V.lock === 'LOCK' ? 'LOCK' : '');
      if (said && said !== lastBusSaid) toast(`The UGV's dashboard shows ${said}`, 'bad');
      lastBusSaid = said;
    }, 200);
    setCamera(cfg.cam);
  }
  function connect(host) {
    host = (host || '').trim();
    if (!host) { $('#connect').classList.add('show'); return; }
    cfg.host = host;
    store.set('host', host);
    Mhc = null;                                // another vehicle: its own heading calibration
    if (qtb) qtb.saveHost(host);
    const hb = host.includes(':') && !host.startsWith('[') ? `[${host}]` : host;
    const url = `ws://${hb}:${cfg.port}`;
    setText($('#set-url'), url);
    $('#set-host').value = host; $('#cn-host').value = host;
    rb.close();
    rb.connect(url);
    subscribeAll();
    hooks.host.forEach(f => f());
    setTimeout(() => {
      if (!rb.open) {
        const n = $('#cn-note');
        n.textContent = `No answer from ${url}. Is autonomy.sh or mission.sh running on the vehicle, and is this machine on its Tailscale?`;
        n.classList.add('show');
      }
    }, 4000);
  }
  // The round trip, every second, over the same socket as everything else: what a camera frame queued ahead costs
  // the controls. A question not answered yet counts as at least that slow (a link that stalls shows at once).
  let rttSent = 0, rttWait = false;
  setInterval(() => {
    if (!rb.open) { rttWait = false; return; }
    const t = now();
    if (rttWait && t - rttSent < 6000) { rb.rtt = Math.max(isNum(rb.rtt) ? rb.rtt : 0, t - rttSent); return; }
    rttWait = true; rttSent = t;
    rb.call('/rosapi/get_time', {}, () => { if (rttSent === t) { rb.rtt = now() - t; rttWait = false; } });
  }, 1000);

  // ---------------- commands ----------------
  function requestDrive(mode) {
    if (!canDrive()) return false;
    if (!rb.open) { toast('Not connected to the vehicle.', 'bad'); return false; }
    if (estop && mode !== 'RC') { toast('E-STOP is on: release it first.', 'bad'); return false; }
    requested = { mode, t: now() };
    rb.publish('/ugv/drive/mode', STR, { data: mode });
    return true;
  }
  function missionCmd(cmd, extra, quiet) {
    if (!canDrive(quiet)) return false;
    if (!rb.open) { if (!quiet) toast('Not connected to the vehicle.', 'bad'); return false; }
    rb.publish('/ugv/mission/command', STR, { data: JSON.stringify(Object.assign({ cmd, src: CID }, extra || {})) });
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
    $('#ov-why').hidden = !o.why;
    confirmCb = o.action;
    $('#confirm').classList.add('show');
    app.classList.add('confirming');
    requestAnimationFrame(() => setKnob(0));
  }
  function closeConfirm() { $('#confirm').classList.remove('show'); app.classList.remove('confirming'); confirmCb = null; $('#ov-why').hidden = true; }
  $('#cf-cancel').onclick = closeConfirm;

  // ---------------- e-stop ----------------
  // The drive node latches the E-STOP (drive_node.py: true = stop until an explicit false). A console used to send true
  // every 0.5 s for as long as its E-STOP was on: a second console's release was undone 0.5 s later, and a phone left
  // with its E-STOP on locked the vehicle in E-STOP for every other console: modes refused, even HOLD (2026-12-16).
  // Now true goes out until the vehicle's state shows the E-STOP (estopAck), then no more; and every console follows
  // the vehicle's own E-STOP: on there (from any console), it shows E-STOP ON and can release it (slide to confirm);
  // released there (from any console), it shows it off. Released here but on again at once: another console still
  // sends it (an older app): said so.
  let estopAck = false, estopSelf = false, releasedAt = -1e9;
  const estopUi = on => {
    setClass($('#btn-estop'), 'on', on);
    $('#btn-estop').textContent = $('#rotate-estop').textContent = on ? 'E-STOP ON' : 'E-STOP';
  };
  function estopOn() {
    if (!estop) toast('E-STOP', 'bad');
    estop = true; estopAck = false; estopSelf = true;
    estopUi(true);
    rb.publish('/ugv/estop', 'std_msgs/msg/Bool', { data: true });
    clearInterval(estopTimer);
    estopTimer = setInterval(() => {
      if (driveFresh() && D.estop) { estopAck = true; clearInterval(estopTimer); estopTimer = null; return; }
      rb.publish('/ugv/estop', 'std_msgs/msg/Bool', { data: true });     // until the vehicle has it
    }, 500);
    resetSticks();
    missionCmd('pause', null, true);
    ovEnd('E-STOP');
    if (cfg.mode === 'drone' && DR()) DR().estop();       // the drones hover (Stop), the UGV stops
  }
  /** This console's E-STOP off (released here, or on the vehicle by another console). */
  function estopClear() {
    estop = false; estopAck = false; estopSelf = false;
    clearInterval(estopTimer); estopTimer = null;
    estopUi(false);
  }
  /** Every 0.2 s: this console's E-STOP follows the vehicle's. */
  function estopWatch() {
    if (!driveFresh()) return;
    if (estop && estopAck && !D.estop) {
      estopClear();
      toast('E-STOP released on the vehicle (from another console, or its drive restarted): it holds.', 'ok');
    } else if (!estop && D.estop && now() - releasedAt > 1500) {
      // on the vehicle, not here: pressed on another console (or, just after a release here, sent again by one)
      const again = now() - releasedAt < 6000;
      estop = true; estopAck = true; estopSelf = false;
      estopUi(true);
      resetSticks();
      ovEnd('E-STOP');
      toast(again ? 'E-STOP on again: another console keeps sending it (an older app sends it every 0.5 s). Release it on that device, or close the app there.'
        : 'E-STOP on the vehicle, pressed on another console. Slide E-STOP here to release it.', 'bad');
    } else if (!estop && D.estop && now() - releasedAt > 500) {
      rb.publish('/ugv/estop', 'std_msgs/msg/Bool', { data: false });      // the release, once more
    }
  }
  setInterval(estopWatch, 200);
  onPress($('#btn-estop'), () => {
    if (!estop) { estopOn(); return; }
    if (!canDrive()) return;                                // any console stops it; the driver (D) releases it
    confirmAction({ title: 'Release the E-STOP?', icon: 'i-remote', kind: 'warn', label: 'Slide to release',
      text: (estopSelf ? '' : 'It was pressed on another console. ') + 'The vehicle then holds still: choose TELEOPERATION or AUTONOMOUS to drive it again.',
      action: () => {
        estopClear();
        releasedAt = now();
        rb.publish('/ugv/estop', 'std_msgs/msg/Bool', { data: false });
        toast('E-STOP released: the vehicle holds. Choose a mode to drive.', 'ok');
      } });
  });
  onPress($('#rotate-estop'), estopOn);   // a phone held upright: the console is covered, its E-STOP is not

  // ---------------- modes ----------------
  function setMode(m, send) {
    if (cal && m !== 'auto') calClose();
    if (!isD()) send = false;                                 // a subscriber (S): only the view changes
    if (send && m === 'teleop') ovEnd('TELEOPERATION');      // the console keeps driving; the mission stays paused
    // DRONE: this console stops driving the UGV (HOLD, if it drove it: MANUAL or an override); AUTO keeps its mission
    const drove = m === 'drone' && (!!ov || (driveFresh() && D.mode === 'MANUAL' && !!T().host) || requested.mode === 'MANUAL');
    if (m === 'drone') ovEnd('DRONE');
    cfg.mode = m;
    store.set('mode', m);
    setClass(app, 'mode-teleop', m === 'teleop');
    setClass(app, 'mode-auto', m === 'auto');
    setClass(app, 'mode-drone', m === 'drone');
    fitToolbar();
    if (m === 'drone') { resetSticks(); hornKey = false; hornHeld.clear(); hornSync(); $('#modesheet').classList.remove('show'); }
    render.wk = null;
    setMain(m === 'auto' ? 'map' : 'video');
    if (DR()) DR().onMode(m);
    setCamera(cfg.cam);        // the big picture: the UGV's camera, or (DRONE) the drone's, the UGV's in the small window
    if (send && m === 'drone') {
      if (drove) requestDrive('HOLD');
      toast('DRONE: the sticks fly the drone picked at the top (D1 / D2). ' + (drove ? 'The UGV holds.'
        : driveFresh() && D.mode === 'AUTO' ? 'The UGV keeps its mission.' : 'The UGV is not driven from here.'));
    } else if (send) {
      if (requestDrive(m === 'auto' ? 'AUTO' : 'MANUAL'))
        toast(m === 'auto' ? 'Autonomous: the vehicle drives itself. Plan a route on the map. Move a stick or tap a gear to take over.'
          : matchMedia('(pointer: coarse)').matches ? 'Teleoperation: left stick throttle, right stick steering; gear N pivots (left = which way, right = how fast).'
          : 'Teleoperation: gear 1 2 3 (D N R), W throttle, A D steer, Q E pivot (in N).');
    }
    drawPlan();
    render();
  }
  // Changing mode or link asks first (slide to confirm): both decide who drives the vehicle.
  const MODE_NAME = { teleop: 'TELEOPERATION', auto: 'AUTONOMOUS', drone: 'DRONE' };
  function askMode(m) {
    if (!isD()) {                                          // a subscriber: the view only, nothing to ask
      if (m !== cfg.mode) { setMode(m, false); toast(`${MODE_NAME[m]}: the view only (S, subscriber). D to drive.`); }
      return;
    }
    if (m === 'auto' && ov) { ovResume(); return; }        // AUTONOMOUS during an override: its RESUME
    if (m === 'drone') {
      if (cfg.mode === 'drone') { toast('Already in DRONE.'); return; }
      const drove = !!ov || (driveFresh() && D.mode === 'MANUAL' && T().host);
      confirmAction({ title: 'Switch to DRONE?', icon: 'i-drone', kind: 'warn', label: 'Slide to switch',
        text: 'The sticks fly the drone picked at the top (D1 / D2), through the drone link on the DGX. ' + (drove
          ? 'The UGV stops and holds: this console stops driving it.'
          : driveFresh() && D.mode === 'AUTO' ? 'The UGV keeps its mission (AUTO); its cameras and the map stay here.'
          : 'The UGV is not driven from here meanwhile; its cameras and the map stay.'),
        action: () => setMode('drone', true) });
      return;
    }
    const active = m === cfg.mode && driveFresh() && D.mode === (m === 'auto' ? 'AUTO' : 'MANUAL') && T().host;
    if (active) { toast(`Already in ${MODE_NAME[m]}.`); return; }
    const linked = rb.open;   // no vehicle: only the view changes
    const flying = cfg.mode === 'drone' && DR() && DR().flying();
    confirmAction({ title: `Switch to ${MODE_NAME[m]}?`, icon: m === 'auto' ? 'i-route' : 'i-sticks', kind: 'warn', label: 'Slide to switch',
      text: (m === 'auto'
        ? 'The vehicle drives itself (AUTO): the map and the mission panel. The remote can take over at any time.'
        : 'This console drives (MANUAL), with the remote on the screen. The remote hands over only when it is on, gear N, sticks at rest; touching it takes control back.')
        + (linked ? '' : ' No vehicle link now: only the view changes.'),
      warn: flying ? `${flying}: it keeps hovering where it is (the sticks here drive the UGV now). Land it first, or come back to DRONE to fly it.` : '',
      action: () => setMode(m, linked) });
  }
  $$('#mode button').forEach(b => { b.onclick = () => askMode(b.dataset.v); });
  // The link. 4G and Starlink are the vehicle's internet (gateway_switcher.py on the DGX): this console drives over it.
  // Lit: what the vehicle is driven over now. The green dot: its internet link. The remote's own 2.4 GHz radio is the
  // Remote button (left), since 2026-12-15 ("remove 2.4 GHz near Starlink, Remote takes it").
  function setLink(v) {
    if (!canDrive()) return;                               // the vehicle's internet: the driver's to switch
    const name = v === '4g' ? '4G' : 'Starlink';
    const take = () => {
      if (cfg.mode === 'teleop' && remoteDrives() && requestDrive('MANUAL'))
        toast(`Teleoperation over ${name}: the remote hands over once it is on, at N, sticks at rest.`);
    };
    if (uplink() === v) { take(); return; }
    if (!cfg.host) { toast('Connect to the vehicle first.', 'bad'); return; }
    gatewaySwitch(v, r => {
      if (r) { toast(r, 'bad'); return; }
      store.set('net', v);
      toast(`Switching the vehicle's internet to ${name}…`);
      take();
      render();
    });
  }
  const LINK_NAME = { '4g': '4G', starlink: 'STARLINK' };
  function askLink(v) {
    const up = uplink();
    if (v === up && !remoteDrives()) { toast(`Already on ${LINK_NAME[v]}.`); return; }
    if (v === up && cfg.mode === 'auto') { toast(`Already on ${LINK_NAME[v]}. Start or resume the mission to hand the drive back from the remote.`); return; }
    let text = v !== up ? `The vehicle's internet moves to ${LINK_NAME[v]}: the video and this link drop for a few seconds.` : `The vehicle stays on ${LINK_NAME[v]}.`;
    if (v === '4g' && v !== up) text += ' Chosen by hand, 4G stays until you change it: no automatic return to Starlink.';
    if (netFresh() && NET.health && NET.health[v] === false) text += ` Its last check found no internet through ${LINK_NAME[v]}.`;
    if (cfg.mode === 'teleop' && remoteDrives()) text += ' Then this console takes the drive back from the remote (once it is on, gear N, sticks at rest).';
    confirmAction({ title: `Switch to ${LINK_NAME[v]}?`, icon: v === '4g' ? 'i-cell' : 'i-sat', kind: 'warn',
      label: 'Slide to switch', text, action: () => setLink(v) });
  }
  $$('#net button').forEach(b => { b.onclick = () => askLink(b.dataset.v); });
  // The switcher's answers (ugv_gcs.py: its replies to a switch, and to the status asked every 3 s). It also fails
  // over on its own: that is told here, as it happens.
  window.gcsNet = js => {
    let r;
    try { r = JSON.parse(js); } catch (e) { return; }
    if (r.ok === false) toast(`Network switch: ${r.error || 'refused'}`, 'bad');
    if (!r.provider) return;
    const was = netFresh() ? NET.provider : '';
    NET = r; NETt = now();
    store.set('net', r.provider);
    if (was && was !== r.provider && /^auto/.test(r.event || ''))
      toast(`The vehicle's internet moved to ${LINK_NAME[r.provider]} by itself (${/down/.test(r.event) ? LINK_NAME[was] + ' down' : LINK_NAME[r.provider] + ' back'}).`,
        /down/.test(r.event) ? 'bad' : 'ok');
  };
  // The gateway switcher: UDP 5005 through the desktop app (ugv_gcs.py); without it (the APK, a phone's browser)
  // HTTP 5006, the same JSON (gateway_switcher.py serve_http).
  const SW_HTTP = 5006;
  function swFetch(path, method) {
    const h = cfg.host.includes(':') && !cfg.host.startsWith('[') ? `[${cfg.host}]` : cfg.host;
    const ctl = new AbortController();
    const t = setTimeout(() => ctl.abort(), 2500);
    return fetch(`http://${h}:${SW_HTTP}${path}`, { method: method || 'GET', cache: 'no-store', signal: ctl.signal })
      .then(r => r.text()).finally(() => clearTimeout(t));
  }
  function gatewaySwitch(v, cb) {
    if (qtb) { qtb.gateway(cfg.host, v, cb); return; }
    swFetch(`/switch?provider=${encodeURIComponent(v)}`, 'POST').then(txt => {
      window.gcsNet(txt);
      let r = {};
      try { r = JSON.parse(txt); } catch (e) { /* not JSON */ }
      cb(r.ok === false ? (r.error || 'refused') : '');
    }).catch(() => cb(`No answer from the gateway switcher (http://${cfg.host}:${SW_HTTP})`));
  }
  setInterval(() => {
    if (!cfg.host) return;
    if (qtb) qtb.gatewayStatus(cfg.host, () => {});
    else swFetch('/status').then(txt => window.gcsNet(txt)).catch(() => { /* none: render says so */ });
  }, 3000);

  // The remote over Ethernet (auto_rf_teensy*.cpp): why it is lost, from what the front Teensy reports (drive_node:
  // teensy.rf). eth: the front's link to the switch; rfage / rfpk: the rear Teensy's packets; rfst: the rear's guard.
  function remoteWhy(t) {
    const r = t.rf;
    if (!r) return 'Remote radio lost';
    if (r.eth === '0') return 'Remote: the front Teensy has no Ethernet link (its cable to the switch, its Ethernet kit)';
    if (!+r.rfpk || +r.rfage > 1000) return `Remote: no packets from the rear Teensy reach the front one${+r.rfbad ? ` (${r.rfbad} dropped: another address or a bad packet)` : ''}`;
    if (r.rfst === 'LOST' || r.rfst === 'KILL') return 'Remote: the rear Teensy hears no TX16S (receiver, its S.Bus wire, the TX16S on and bound)';
    return 'Remote radio lost';
  }
  const rfDetail = t => t.rf ? ` · Ethernet ${t.rf.eth === '1' ? 'up' : 'down'}, packets ${t.rf.rfpk || 0}, last ${t.rf.rfage || '-'} ms, rear ${t.rf.rfst || '-'}` : '';

  // who drives: the pill and its sheet
  function who() {
    if (!rb.open) return { text: 'No vehicle link', cls: 'bad', title: 'Not connected', why: cfg.host ? `Trying ${rb.url}…` : 'Set the vehicle address.' };
    if (!driveFresh()) return { text: 'Drive not running', cls: 'warn', title: 'No drive data', why: 'Start autonomy.sh or drive.sh on the vehicle.' };
    const t = D.teensy || {};
    if (D.estop) return { text: 'E-STOP', cls: 'bad', title: 'Emergency stop', why: 'Everything is stopped. Release the E-STOP, then choose a mode.' };
    if (!t.connected) return { text: 'No drive Teensy', cls: 'bad', title: 'Drive Teensy not found',
      why: t.hint ? `A Teensy is on USB with another name: ${t.hint}.` : 'The drive Teensy (UGV-DRIVE) is not on the DGX\'s USB.' };
    if (D.engaging) return { text: 'Handing over…', cls: 'warn', title: 'Asking the remote to hand over',
      why: t.ready && t.ready !== '-' ? `Waiting: ${t.ready_text || t.ready}.` : 'The remote must be on, gear switch at N, sticks at rest.' };
    if (t.host && D.mode === 'MANUAL' && otherDrives())
      return { text: `Teleop · ${driverNow().name}`, cls: 'warn', title: `${driverNow().name} drives (D)`,
        why: 'That console is the driver. This one watches (S): D at the top left once it lets go.' };
    if (t.host) {
      if (!t.armed) return { text: 'Arming…', cls: 'warn', title: 'Arming', why: 'Gear N and stop for 2 s, then it drives.' };
      const name = { MANUAL: 'Teleoperation', AUTO: 'Autonomous', HOLD: 'Holding' }[D.mode] || D.mode;
      return { text: name + (D.mode === 'MANUAL' ? ` · ${t.gear || NO}` : D.mode === 'AUTO' && missionFresh() ? ` · ${M.state.toLowerCase()}` : ''),
        cls: 'ok', title: `${name}: the DGX drives`, why: 'Touch any stick on the remote to take over at once.' };
    }
    return { text: 'Remote · 2.4 GHz', cls: '', title: 'The remote has control (2.4 GHz)',
      why: t.ready === '-' ? 'The remote is hands-off: TELEOPERATION or AUTONOMOUS can take over.' : t.ready_text ? `To hand over: ${t.ready_text}.` : '' };
  }
  $('#pill-state').onclick = () => { if (cfg.mode === 'drone' && DR()) { DR().sheet(); return; } $('#modesheet').classList.toggle('show'); };
  $('#ms-x').onclick = () => $('#modesheet').classList.remove('show');
  $('#ms-hold').onclick = () => { if (requestDrive('HOLD')) toast('Hold: the DGX holds the vehicle still.'); };
  // Remote: the remote drives, over its own 2.4 GHz radio (the way sbus_to_uart passes it to the UGV); the sticks on
  // the screen show its sticks live (blue). Lit while it drives.
  function remoteMode() {
    if (remoteDrives()) { toast('The remote already drives, over its 2.4 GHz radio.'); return; }
    const noRemote = driveFresh() && T().fw === 'auto';      // auto_teensy.cpp: no remote on the vehicle
    if (requestDrive('RC')) toast(noRemote ? 'Remote (2.4 GHz): this drive firmware (auto_teensy) has no remote: the vehicle holds.'
      : 'Remote (2.4 GHz): the remote drives, over its own radio. Its sticks show here, live.', noRemote ? 'bad' : '');
  }
  $('#ms-rc').onclick = remoteMode;
  $('#act-hold').onclick = $('#ms-hold').onclick;
  $('#act-rc').onclick = remoteMode;

  // ---------------- autonomous actions ----------------
  function missionState() { return missionFresh() ? M.state : ''; }
  $('#act-start').onclick = () => {
    if (!canDrive()) return;
    const st = missionState();
    if (st === 'RUNNING' || st === 'STARTING') { missionCmd('pause'); return; }
    if (st === 'PAUSED') { if (!needHcal()) missionCmd('resume'); return; }
    startMission();
  };
  function startMission() {
    if (!canDrive()) return;
    const st = missionState();
    if (!['READY', 'DONE', 'FAILED', 'PAUSED'].includes(st)) { toast(st ? 'Plan a route first (Plan route).' : 'No mission node on the vehicle.', 'bad'); return; }
    if (needHcal()) return;                                  // the heading calibration first (2026-12-17)
    const p = M.progress || {};
    const hs = hcalStatus();
    const warn = D && D.auto_ready === false ? 'AUTO is not available: ' + (D.auto_problems || []).join('; ') : '';
    confirmAction({ title: 'Start the mission?', icon: 'i-flag', kind: warn ? 'warn' : 'ok', label: 'Slide to start',
      text: `${fmtDist(p.total_m)}: ${fmtDist(p.road_m)} on roads, ${fmtDist(p.offroad_m)} off-road. The remote must be on and hands-off; touch a stick to take over.`
        + (hs.required && isNum(hs.yaw) ? ` Heading calibrated ${ago(hs.age_s)} (${deg3(hs.yaw)}).` : ''),
      warn, action: () => { missionCmd('start'); toast('Starting the mission…'); } });
  }
  $('#act-home').onclick = () => {
    if (!canDrive()) return;
    if (!missionFresh() || !M.home) { toast('No home yet (it is the first GPS fix).', 'bad'); return; }
    if (needHcal()) return;
    confirmAction({ title: 'Return home?', icon: 'i-home', kind: 'warn', label: 'Slide to go home',
      text: 'Back the way the vehicle came, along its trail, to the home point.', action: () => missionCmd('rth') });
  };
  $('#act-stop').onclick = () => { if (missionCmd('abort')) toast('Mission stopped: the vehicle holds.'); };

  // ---------------- the sticks on the screen, in the remote's channels ----------------
  // D and R: left stick = throttle, up from the middle only (CH2), right stick = steering, left / right (CH1).
  // N (pivot): swapped: left stick = which way it turns (rotate, CH4), right stick = how fast (rotation speed, CH3,
  // up only). The gear switch: D N R. They go to the vehicle as stick % (/ugv/drive/sticks): auto_teensy.cpp drives
  // with them (T in D / R, P in N), with its own caps and ramps. While the remote itself drives (2.4 GHz), they show
  // the remote's sticks, live.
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
  const pivot = () => gear === 'N';
  // which way each stick moves, by gear: a throttle (up only) or a direction (left / right only)
  const AXES = { l: () => pivot() ? { xOnly: true } : { yOnly: true, upOnly: true },
    r: () => pivot() ? { yOnly: true, upOnly: true } : { xOnly: true } };
  function makeStick(el, key) {
    let id = null, cx = 0, cy = 0, r = 1;
    function move(e) {
      const opt = AXES[key]();
      let dx = opt.yOnly ? 0 : e.clientX - cx, dy = opt.xOnly ? 0 : e.clientY - cy;
      if (opt.upOnly && dy > 0) dy = 0;          // a throttle: below the middle is "stop", as on the remote
      const d = Math.hypot(dx, dy);
      if (d > r) { dx *= r / d; dy *= r / d; }
      stick[key] = [dx / r, -dy / r];
      knobAt(el, stick[key][0], stick[key][1]);
      if (cfg.mode === 'auto') maybeTakeOver('stick');
    }
    el.addEventListener('pointerdown', e => {
      if (id !== null || live) return;
      if (!canDrive()) return;                               // a subscriber's sticks do nothing
      if (cfg.mode === 'teleop' && !(driveFresh() && D.mode === 'MANUAL') && requested.mode !== 'MANUAL')
        toast('The vehicle is not in TELEOPERATION: press TELEOP first (it is holding).');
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
  makeStick($('#stick-l'), 'l');
  makeStick($('#stick-r'), 'r');
  /** What the operator holds, -1..1, from the screen, else the keys, else a gamepad / the transmitter on USB. */
  function inputs() {
    const k = (a, b) => (keys.has(a) ? 1 : 0) - (keys.has(b) ? 1 : 0);
    const p = pad || { steer: 0, thr: 0, rotate: 0 };
    const pick = (...v) => v.find(x => Math.abs(x) > 0.02) || 0;
    const n = pivot(), thr = n ? stick.r : stick.l, dir = n ? stick.l : stick.r;
    return { steer: pick(n ? 0 : dir[0], k('d', 'a'), p.steer), up: Math.max(0, pick(thr[1], keys.has('w') ? 1 : 0, p.thr)),
      rot: pick(n ? dir[0] : 0, k('e', 'q'), p.rotate) };
  }
  /** The remote on the screen as the radio would carry it, in stick %: gear, throttle (D R), steering, rotation speed (N), rotate. */
  function sticksNow() {
    const i = inputs(), pct = v => Math.round(clamp1(v) * 100), up = i.up * cfg.scale;
    return { gear, thr: gear === 'N' ? 0 : pct(up), steer: pct(i.steer), speed: gear === 'N' ? pct(up) : 0, rotate: pct(i.rot) };
  }
  function setGear(g, from) {
    if (!GEARS.includes(g) || live) return;
    if (!canDrive(from === 'gamepad')) return;
    // In autonomous a gear is the operator taking over (and, the sticks at rest, stopping), the same gear too
    if (cfg.mode === 'auto' && !ov && !takeOver(from || 'gear')) return;
    if (g === gear) return;
    if (cfg.mode === 'teleop' && !(driveFresh() && D.mode === 'MANUAL') && requested.mode !== 'MANUAL')
      toast('The vehicle is not in TELEOPERATION: press TELEOP first (it is holding).');
    if (inputs().up > 0.02) toast('Gear changed with the throttle up: the vehicle stops until the throttle is back at stop, as with the remote.');
    gear = g;
    $('#gear').dataset.g = g;
    stick.l = [0, 0]; stick.r = [0, 0];        // the sticks change what they do: a held one starts again from the middle
    $$('#stick-l, #stick-r').forEach(el => knobAt(el, 0, 0));
  }
  $$('#gear button').forEach(b => onPress(b, () => setGear(b.dataset.g)));   // a switch: at the touch, any finger
  function resetSticks() {
    stick.l = [0, 0]; stick.r = [0, 0]; keys.clear();
    gear = 'N';
    if (!live) $('#gear').dataset.g = 'N';
    $$('#stick-l, #stick-r').forEach(el => knobAt(el, 0, 0));
  }
  // ---- one console drives: D (driver) / S (subscriber) (2026-12-17) ----
  // Two or more phones and tablets on one vehicle clashed (2026-12-16: both sent their sticks, N, D, N, D ...; an old
  // one kept the E-STOP on). Every console now starts as S, a subscriber: it shows the cameras, the map and the
  // readouts (the driver's sticks too, live) and sends nothing that moves the vehicle: no sticks, modes, missions,
  // horn, lens, internet switch, heading calibration or drone commands; its mode buttons change only its view. The
  // E-STOP: any console presses it, only the driver releases it. D (top left) asks the vehicle to make this console
  // the driver (/ugv/drive/driver {op: claim, id, name}); the drive node grants it only while nobody else is
  // (ugv_drive/driver_lock.py). The driver says it is there every second (beat) and stops being the driver when its
  // operator taps S (release; in MANUAL the vehicle holds) or after DRIVER_GONE of silence (its link dropped): then
  // another console can be. The vehicle takes the sticks only from the driver and the mission node its commands. With
  // a drive node from before (no driver_lock in its state) the consoles keep it among themselves, from their beats.
  const DRIVER = '/ugv/drive/driver', DRIVER_GONE = 5000;
  const CID = (() => {                         // this console (a tab: sessionStorage, so a reload keeps it)
    const fresh = () => Math.random().toString(36).slice(2, 10);
    try { let c = sessionStorage.getItem('ugv.cid'); if (!c) { c = fresh(); sessionStorage.setItem('ugv.cid', c); } return c; } catch (e) { return fresh(); }
  })();
  const DEVICE = (() => {
    const m = navigator.userAgent.match(/Android [\d.]+; ([^;)]+?)(?: Build|\))/);
    return m ? m[1].trim() : IN_APK ? 'Android' : /Mobile|Android/.test(navigator.userAgent) ? 'Phone' : 'Desktop';
  })();
  let role = 'S', roleAsk = 0, roleLost = 0, beatAt = -1e9, needAt = -1e9;
  let peer = { id: '', name: '', at: -1e9 };   // another console's beats (a drive node without the lock)
  const isD = () => role === 'D';
  const vlock = () => driveFresh() && D.driver_lock === true;
  /** The driver now: { id, name, mine } or null. */
  function driverNow() {
    if (vlock()) { const d = D.driver; return d && d.id ? { id: d.id, name: d.name || 'another console', mine: d.id === CID } : null; }
    if (isD()) return { id: CID, name: DEVICE, mine: true };
    return peer.id && now() - peer.at < DRIVER_GONE ? { id: peer.id, name: peer.name, mine: false } : null;
  }
  const otherDrives = () => { const d = driverNow(); return !!d && !d.mine; };
  function driverSay(op) { if (rb.open) rb.publish(DRIVER, STR, { data: JSON.stringify({ op, id: CID, name: DEVICE }) }); }
  /** What only the driver may do: true on the driver; on a subscriber false, and why (at most every 2.5 s). */
  function canDrive(quiet) {
    if (isD()) return true;
    if (!quiet && now() - needAt > 2500) {
      needAt = now();
      const d = driverNow();
      toast(d && !d.mine ? `Subscriber (S): ${d.name} is the driver. This console watches; D (top left) once it lets go.`
        : 'Subscriber (S): this console only watches. Tap D (top left) to drive.', 'bad');
    }
    return false;
  }
  function setRole(r) {
    role = r === 'D' ? 'D' : 'S';
    setClass(app, 'role-d', role === 'D');
    setClass(app, 'role-s', role !== 'D');
    if (role !== 'D') {
      roleLost = 0;
      if (ov) ovEnd('lost the drive');
      resetSticks(); keys.clear(); pad = null;
      hornKey = false; hornHeld.clear(); hornSync();
      ptzRelease();
      if (cal) calClose();
    }
    drawPlan();                                  // the points: dragged only by the driver
    render();
  }
  function becomeD() {
    if (isD()) { toast('This console is the driver (D).'); return; }
    if (!rb.open) { toast('Not connected to the vehicle.', 'bad'); return; }
    const d = driverNow();
    if (d && !d.mine) {
      toast(`${d.name} is the driver: this console can be once it switches to S, or ${DRIVER_GONE / 1000} s after its link is gone.`, 'bad');
      return;
    }
    roleAsk = now();
    driverSay('claim');
    if (!vlock()) { roleAsk = 0; setRole('D'); toast('You are the driver (D).', 'ok'); }   // no lock on the vehicle: no answer to wait for
    render();
  }
  function becomeS() {
    if (!isD()) { if (roleAsk) { roleAsk = 0; driverSay('release'); render(); } return; }
    const manual = driveFresh() && D.mode === 'MANUAL' && !!T().host;
    const go = () => {
      if (ov) ovEnd('hold');
      if (manual) requestDrive('HOLD');
      driverSay('release');
      setRole('S');
      toast('Subscriber (S): this console only watches now. ' + (manual ? 'The vehicle holds; ' : driveFresh() && D.mode === 'AUTO' ? 'The mission goes on; ' : '')
        + 'another console can be the driver.');
    };
    if (manual) confirmAction({ title: 'Stop being the driver?', icon: 'i-hand', kind: 'warn', label: 'Slide to let go',
      text: 'This console stops driving: the vehicle holds, and another console can then be the driver (D).', action: go });
    else go();
  }
  /** Every 200 ms: the vehicle's answer to D, the beat, and losing the drive to another console. */
  function roleTick() {
    if (!rb.open) return;
    const d = vlock() ? D.driver : null, mine = !!(d && d.id === CID);
    if (roleAsk && vlock()) {
      if (mine) { roleAsk = 0; setRole('D'); toast('You are the driver (D): this console drives the vehicle.', 'ok'); }
      else if (now() - roleAsk > 2500) {
        roleAsk = 0;
        toast(d && d.id ? `${d.name || 'Another console'} is the driver: not this console.` : 'The vehicle did not answer: tap D again.', 'bad');
        render();
      }
    }
    if (!isD()) return;
    if (now() - beatAt >= 1000) { beatAt = now(); driverSay('beat'); }
    if (!vlock() || mine || roleAsk) { roleLost = 0; return; }
    roleLost = roleLost || now();
    if (d && d.id) { setRole('S'); toast(`${d.name || 'Another console'} is the driver now: this console only watches (S).`, 'bad'); }
    else if (now() - roleLost > 3000) { setRole('S'); toast('The vehicle no longer has this console as its driver: S. Tap D to drive again.', 'bad'); }
  }
  setInterval(roleTick, 200);
  $$('#role button').forEach(b => { b.onclick = () => (b.dataset.v === 'D' ? becomeD() : becomeS()); });
  setClass(app, 'role-s', true);
  function roleRender() {
    const dn = driverNow(), bd = $('#role button[data-v=D]');
    $$('#role button').forEach(b => setClass(b, 'on', b.dataset.v === role));
    setClass(bd, 'taken', !!dn && !dn.mine);
    setClass(bd, 'asking', !!roleAsk);
    const t = isD() ? `D: this console is the driver (${DEVICE}). S: let go, only watch.`
      : dn && !dn.mine ? `S: this console watches. ${dn.name} is the driver (D).` : 'S: this console watches. D: drive (no console does now).';
    if ($('#role').title !== t) $('#role').title = t;
    setText($('#ms-driver'), !rb.open ? NO : dn ? (dn.mine ? `this console (${DEVICE})` : dn.name) : 'nobody: every console watches');
  }
  // 10 Hz, zeros included, while the vehicle is (or was just asked to be) in teleoperation and THIS console drives:
  // silence = the operator is gone.
  setInterval(() => {
    const manual = (driveFresh() && D.mode === 'MANUAL') || requested.mode === 'MANUAL';
    if (!rb.open || !manual || estop || !isD()) return;
    const s2 = cfg.mode === 'drone' ? STOPPED : sticksNow();
    rb.publish('/ugv/drive/sticks', STR, { data: JSON.stringify(Object.assign({ src: CID }, s2)) });
  }, 100);
  const STOPPED = { gear: 'N', thr: 0, steer: 0, speed: 0, rotate: 0 };   // DRONE: the UGV's sticks at rest, whatever is touched
  const KEYS = { KeyW: 'w', ArrowUp: 'w', KeyA: 'a', ArrowLeft: 'a', KeyD: 'd', ArrowRight: 'd', KeyQ: 'q', KeyE: 'e' };
  const GEARKEY = { Digit1: 'D', Digit2: 'N', Digit3: 'R', Numpad1: 'D', Numpad2: 'N', Numpad3: 'R' };
  window.addEventListener('keydown', e => {
    if (e.target && e.target.tagName === 'INPUT') return;
    if (e.code === 'Space') { e.preventDefault(); estopOn(); return; }
    if (e.code === 'KeyC') { switchCamera(); return; }
    if (e.code === 'KeyM' && cfg.mode === 'auto') { setPanel(cfg.panel !== 'open'); return; }
    if (e.code === 'KeyH') { if (!e.repeat && canDrive()) { hornKey = true; hornSync(); } return; }
    if (cfg.mode === 'drone') return;                       // the keys drive the UGV: not while the sticks fly a drone
    if ((GEARKEY[e.code] || KEYS[e.code]) && !isD()) {      // a subscriber: the arrows still pan the map
      if (!e.code.startsWith('Arrow')) canDrive();
      return;
    }
    if (GEARKEY[e.code]) { setGear(GEARKEY[e.code], 'key'); return; }
    if (KEYS[e.code]) {
      // in autonomous the arrows pan the map (Leaflet): only W A D Q E take over; once overriding, the arrows drive too
      if (cfg.mode === 'auto' && !ov && e.code.startsWith('Arrow')) return;
      keys.add(KEYS[e.code]); e.preventDefault();
      if (cfg.mode === 'auto') maybeTakeOver('key');
    }
  });
  window.addEventListener('keyup', e => { if (KEYS[e.code]) keys.delete(KEYS[e.code]); if (e.code === 'KeyH') { hornKey = false; hornSync(); } });
  window.addEventListener('blur', () => { keys.clear(); hornKey = false; hornHeld.clear(); hornSync(); });

  // ---------------- the horn ----------------
  // Two see-through red circles, one by each stick: the horn sounds only while BOTH are held (two thumbs, so a
  // stray touch does not sound it), or while H is held. One held alone: the other one pulses (press me too).
  // /ugv/horn (std_msgs/Bool): true every 0.2 s while sounding, false once at the release. Nothing on the vehicle
  // sounds it yet (2026-12-15): whatever drives the horn should stop 0.5 s after the last true, so a link that
  // drops mid-press does not leave it on. Works in every mode, E-STOP included.
  const HORN = '/ugv/horn';
  const hornBtns = [$('#horn-l'), $('#horn-r')];
  const hornHeld = new Map();          // button -> the pointer holding it
  let hornTimer = null, hornKey = false, hornMouseHint = -1e9;
  function hornOn() {
    if (hornTimer) return;
    if (!rb.open) toast('Not connected to the vehicle.', 'bad');
    rb.publish(HORN, 'std_msgs/msg/Bool', { data: true });
    hornTimer = setInterval(() => rb.publish(HORN, 'std_msgs/msg/Bool', { data: true }), 200);
  }
  function hornOff() {
    if (!hornTimer) return;
    clearInterval(hornTimer); hornTimer = null;
    rb.publish(HORN, 'std_msgs/msg/Bool', { data: false });
  }
  function hornSync() {
    const both = hornBtns.every(b => hornHeld.has(b));
    if (hornKey || both) hornOn(); else hornOff();
    for (const b of hornBtns) {
      setClass(b, 'held', hornHeld.has(b));
      setClass(b, 'want', hornHeld.size === 1 && !hornHeld.has(b));
      setClass(b, 'on', !!hornTimer);
    }
  }
  for (const b of hornBtns) {
    b.dataset.press = '';
    b.addEventListener('pointerdown', e => {
      if (e.button > 0) return;
      e.preventDefault();
      if (!canDrive()) return;
      hornHeld.set(b, e.pointerId);
      try { b.setPointerCapture(e.pointerId); } catch (x) { /* the release still comes as pointerup */ }
      hornSync();
      if (e.pointerType === 'mouse' && now() - hornMouseHint > 15000) {
        hornMouseHint = now();
        toast('The horn needs both red circles held together. With a mouse: hold H.');
      }
    });
    for (const ev of ['pointerup', 'pointercancel', 'lostpointercapture'])
      b.addEventListener(ev, e => { if (hornHeld.get(b) === e.pointerId) { hornHeld.delete(b); hornSync(); } });
  }

  // ---------------- override: the operator takes the sticks from AUTO ----------------
  // In AUTONOMOUS the sticks and the gear switch are on the screen too. A stick moved past OV_STICK (a bare touch is
  // not enough), a gear tapped, a drive key, or a gamepad past OV_PAD takes the drive at once, with no question:
  // MANUAL, the mission told to wait ("override": paused WITHOUT asking for HOLD, which would take the drive back
  // from these sticks), the camera big. The console's gear follows the vehicle's while AUTO drives, so the sticks
  // take over in the gear it is in; a gear tapped with the sticks at rest stops it. RESUME AUTO (slide to confirm)
  // gives the drive back: the mission goes on from where the vehicle is. After that the sticks must come back to
  // rest before they can take over again. Each override goes to the vehicle (/ugv/override/event: start, why, end),
  // where override_recorder_node.py keeps what the autonomy saw and planned and what the operator drove instead
  // (outputs/overrides/). The edge cases: ugv/tools/gcs/README.md, "Override".
  const OV_STICK = 0.15, OV_PAD = 0.25;
  const OV_TOPIC = '/ugv/override/event';
  const OV_REASON = { wrong_path: 'wrong path', obstacle: 'obstacle', terrain: 'bad ground', edge: 'off the road', stuck: 'stuck', other: 'other' };
  let ov = null, ovRearm = true, padGear = '';
  const stickOut = () => Math.max(Math.abs(stick.l[0]), Math.abs(stick.l[1]), Math.abs(stick.r[0]), Math.abs(stick.r[1]));
  const padOut = () => pad ? Math.max(Math.abs(pad.steer), pad.thr, Math.abs(pad.rotate)) : 0;
  const atRest = () => !keys.size && stickOut() < 0.05 && padOut() < 0.1;
  function ovSend(event, extra) {
    if (!ov) return;
    const v = missionFresh() ? M.vehicle || {} : {};
    // a picked-up override (the page reloaded during one) has no id here: the vehicle applies it to the open one
    rb.publish(OV_TOPIC, STR, { data: JSON.stringify(Object.assign({ event, id: ov.adopted ? '' : ov.id, time: new Date().toISOString(),
      console: IN_APK ? 'apk' : qtb ? 'desktop' : 'browser', lat: v.fix ? v.lat : null, lon: v.fix ? v.lon : null }, extra || {})) });
  }
  function maybeTakeOver(trigger) {
    if (cfg.mode !== 'auto' || ov || !ovRearm || live) return;
    if (keys.size || stickOut() > OV_STICK || padOut() > OV_PAD) takeOver(trigger);
  }
  /** The operator takes the drive from AUTO (or from HOLD, in autonomous): true if the console now drives. */
  function takeOver(trigger) {
    if (ov) return true;
    if (!canDrive()) return false;
    if (estop) { toast('E-STOP is on: release it first.', 'bad'); return false; }
    if (!rb.open) { toast('Not connected to the vehicle.', 'bad'); return false; }
    const st = missionState(), p = missionFresh() ? M.progress || {} : {};
    ov = { id: 'ov' + Date.now().toString(36), t0: now(), trigger, reason: '', note: '', mission: st,
      wasAuto: driveFresh() && D.mode === 'AUTO' };
    requestDrive('MANUAL');                                  // the sticks go out from now on (10 Hz)
    if (['RUNNING', 'STARTING'].includes(st)) missionCmd('override', null, true);
    ovSend('start', { trigger, drive: driveFresh() ? D.mode : '', mission: st, gear,
      wp: p.wp_total ? `${p.wp_next}/${p.wp_total}` : '', segment: p.segment_kind || '' });
    ovWhyReset();
    setClass(app, 'overriding', true);
    if (main !== 'video') setMain('video');                  // driving needs the camera
    // no toast: the OVERRIDE bar says it, and a toast would cover the horn on a narrow phone
    log(`Override (${trigger}): drive ${driveFresh() ? D.mode : '?'}, mission ${st || '-'}: the console drives`);
    render();
    return true;
  }
  function ovEnd(outcome) {
    if (!ov) return;
    const dur = (now() - ov.t0) / 1000;
    ovSend('end', { outcome, duration_s: +dur.toFixed(1), reason: ov.reason, note: ov.note });
    log(`Override ended: ${outcome} after ${dur.toFixed(0)} s${ov.reason ? ` (${OV_REASON[ov.reason]})` : ''}`);
    ov = null;
    ovRearm = atRest();
    setClass(app, 'overriding', false);
    render();
  }
  /** What RESUME gives the drive back to: 'mission' (resumed), 'auto' (AUTO asked here), '' (HOLD). */
  function ovBack() {
    const st = missionState();
    if (st === 'PAUSED') return 'mission';
    if (['RUNNING', 'STARTING'].includes(st)) return 'auto';   // a mission node without "override": it waits for AUTO
    if (ov && ov.wasAuto && !['RUNNING', 'STARTING'].includes(ov.mission)) return 'auto';   // AUTO without a mission
    return '';
  }
  function ovResume() {
    if (!ov) return;
    const back = ovBack();
    confirmAction({ title: back ? 'Give the drive back to AUTO?' : 'Stop driving?', icon: back ? 'i-route' : 'i-stop', kind: 'warn',
      label: back ? 'Slide to resume' : 'Slide to hold',
      text: back === 'mission' ? 'The mission goes on from where the vehicle is now. The sticks do nothing in AUTO.'
        : back ? 'The vehicle drives itself again. The sticks do nothing in AUTO.' : 'There is no mission to go back to: the vehicle holds still.',
      why: true,
      action: () => {
        if (!ov) return;
        const b = ovBack();
        // the mission asks for AUTO itself: expected here too, so the drive still in MANUAL a moment longer is not
        // taken for another override (ovWatch); the stick stream stops with MANUAL
        if (b === 'mission') { missionCmd('resume'); requested = { mode: 'AUTO', t: now() }; } else requestDrive(b ? 'AUTO' : 'HOLD');
        ovEnd(b ? 'resumed' : 'hold');
      } });
  }
  $('#ov-resume').onclick = ovResume;
  function ovWhyReset() { $('#ov-note').value = ''; $$('#ov-why button').forEach(b => setClass(b, 'on', false)); }
  $$('#ov-why button').forEach(b => { b.onclick = () => {
    if (!ov) return;
    ov.reason = ov.reason === b.dataset.r ? '' : b.dataset.r;
    $$('#ov-why button').forEach(x => setClass(x, 'on', x.dataset.r === ov.reason));
    ovSend('reason', { reason: ov.reason, note: ov.note });
  }; });
  $('#ov-note').addEventListener('change', e => {
    if (!ov) return;
    ov.note = e.target.value.trim().slice(0, 300);
    ovSend('reason', { reason: ov.reason, note: ov.note });
  });
  $('#ov-note').addEventListener('keydown', e => { if (e.key === 'Enter') e.target.blur(); });
  /** Ended elsewhere (the mission's Resume, the status sheet's Hold, another console), or picked up after a reload. */
  function ovWatch() {
    if (!ov && !ovRearm && atRest()) ovRearm = true;
    if (ov) {
      if (driveFresh() && D.mode !== 'MANUAL' && requested.mode !== 'MANUAL' && now() - ov.t0 > 2500)
        ovEnd(D.mode === 'AUTO' ? 'resumed' : `drive ${D.mode}`);
    } else if (cfg.mode === 'auto' && driveFresh() && D.mode === 'MANUAL' && T().host && !estop && !requested.mode) {
      ov = { id: '', t0: now(), trigger: 'picked up', reason: '', note: '', mission: missionState(), wasAuto: false, adopted: true };
      ovWhyReset();
      setClass(app, 'overriding', true);
    }
  }
  setInterval(ovWatch, 200);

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
  // FRONT is the CCTV camera on the rear hoop, looking forward over the vehicle, REAR the rear one, and ZOOM the
  // zoom camera: IP cameras (config/ipcams.yaml: cctv, rear, zoom). IMX900 is the USB camera the terrain semantics
  // see. CAMS are the camera buttons and the C key's order; risk (SAM 3.1 on the IMX900) is chosen in the settings only.
  const IPCAM = { front: 'cctv', rear: 'rear', zoom: 'zoom' };
  const CAMS = ['front', 'rear', 'zoom', 'imx900'];
  const CAM_NAME = { front: 'Front camera (CCTV)', rear: 'Rear camera', zoom: 'Zoom camera', risk: 'Terrain risk (SAM 3.1)', imx900: 'IMX900 camera' };
  let lastFrame = -1e9, camTopic = '', camCb = null;
  // The camera gives way to the controls: one frame per VIDEO_MS[tier] ms, the tier from the round trip (a JPEG
  // frame is ~50 kB on the wire, the sticks 100 bytes; on the 4G's ~0.5 MB/s, 10 frames a second is all of it).
  // Slower at once; faster one step at a time, after 8 s of a better link. While the sticks are held, one step
  // slower again: the commands and the vehicle's state first, the picture after.
  const VIDEO_MS = [100, 200, 500, 1000, 2000];
  const VIDEO_RTT = [250, 500, 1000, 2000];         // round trip (ms) below which tier 0, 1, 2, 3; above: 4
  let vTier = 0, vBetter = 0, vBase = 0, rtcOkSince = 0;
  const vidMs = () => VIDEO_MS[vTier];
  function adaptVideo() {
    if (!rb.open) return;
    const r = isNum(rb.rtt) ? rb.rtt : 0;
    let want = VIDEO_RTT.findIndex(x => r < x);
    if (want < 0) want = VIDEO_RTT.length;
    vBase = want;
    rtcWatch();
    rearWatch();
    if (!camTopic) return;
    const held = $$('.stick.active').length > 0 || keys.size > 0;
    if (held && want > 0) want = Math.min(VIDEO_MS.length - 1, want + 1);
    let tier = vTier;
    if (want > vTier) { tier = want; vBetter = 0; }
    else if (want < vTier) {
      if (!vBetter) vBetter = now();
      if (now() - vBetter > 8000) { tier = vTier - 1; vBetter = 0; }
    } else vBetter = 0;
    if (tier !== vTier) { vTier = tier; rb.subscribe(camTopic, 'sensor_msgs/msg/CompressedImage', camCb, vidMs()); }
  }
  setInterval(adaptVideo, 500);

  // ---- H.264 over WebRTC: scripts/run/module/video_relay.sh (MediaMTX) on the vehicle, WHEP on port 8889 ----
  // The IP cameras' own H.264, untouched, on a connection of its own (UDP), played by the phone's decoder: 20-30 fps
  // in 1.1-1.6 Mbit/s (measured 2026-12-10, Chrome on the DGX over Tailscale), where the JPEG is 10 fps on the
  // rosbridge socket. Only where H.264 plays (the APK, a phone's browser; not the desktop's Qt WebEngine), and only
  // on a good link (round trip under 500 ms; 15 s of that before going back to it). Otherwise, or when it fails,
  // the JPEG, adapting as above; WebRTC is tried again 30 s after a failure.
  const RTC_PORT = 8889;
  const H264 = (() => {
    try { return RTCRtpReceiver.getCapabilities('video').codecs.some(c => /h264/i.test(c.mimeType)); } catch (e) { return false; }
  })();
  let rtc = null, rtcBackoff = 0, rtcWhy = '';
  const vrtc = $('#vrtc');
  const rtcWanted = src => H264 && cfg.rtc && !!IPCAM[src] && rb.open && vBase <= 1 && now() > rtcBackoff;
  /** One WHEP session into hold.el (a <video>); hold.live() says whether it is still wanted, hold.fail(why) gives up. */
  async function whepOpen(url, hold) {
    const pc = new RTCPeerConnection();
    hold.pc = pc;
    pc.addTransceiver('video', { direction: 'recvonly' });
    pc.ontrack = e => {
      if (!hold.live()) return;
      hold.el.srcObject = e.streams && e.streams[0] ? e.streams[0] : new MediaStream([e.track]);
      hold.el.play().catch(() => { /* muted: plays */ });
    };
    pc.onconnectionstatechange = () => {
      if (hold.live() && ['failed', 'closed'].includes(pc.connectionState)) hold.fail(`connection ${pc.connectionState}`);
    };
    await pc.setLocalDescription(await pc.createOffer());
    await new Promise(res => {               // every candidate in the offer (no trickle): quick on a LAN / Tailscale
      if (pc.iceGatheringState === 'complete') { res(); return; }
      const t = setTimeout(res, 1500);
      pc.addEventListener('icegatheringstatechange', () => { if (pc.iceGatheringState === 'complete') { clearTimeout(t); res(); } });
    });
    const ctl = new AbortController(), t = setTimeout(() => ctl.abort(), 12000);   // the camera opens on demand: ~1 s
    try {
      const r = await fetch(url, { method: 'POST', headers: { 'Content-Type': 'application/sdp' },
        body: pc.localDescription.sdp, signal: ctl.signal });
      if (r.status !== 201) throw new Error(`${r.status} ${(await r.text()).slice(0, 100)}`);
      const loc = r.headers.get('Location');
      hold.session = loc ? new URL(loc, url).href : '';
      if (!hold.live()) {                      // another camera was chosen meanwhile: this one is not wanted
        if (hold.session) fetch(hold.session, { method: 'DELETE' }).catch(() => { /* gone already */ });
        pc.close();
        return;
      }
      await pc.setRemoteDescription({ type: 'answer', sdp: await r.text() });
    } finally { clearTimeout(t); }
  }
  function rtcClose() {
    if (!rtc) return;
    const r = rtc;
    rtc = null;
    try { if (r.pc) r.pc.close(); } catch (e) { /* closed */ }
    if (r.session) fetch(r.session, { method: 'DELETE' }).catch(() => { /* gone already */ });
    vrtc.srcObject = null;
    vrtc.classList.remove('on');
  }
  function rtcFail(why) {
    if (!rtc) return;
    rtcClose();
    rtcBackoff = now() + 30000;
    rtcWhy = why;
    log(`Video: H.264 (WebRTC) ${why}: JPEG over rosbridge for now`);
    setCamera(cfg.cam);
  }
  const whepUrl = src => {
    const h = cfg.host.includes(':') && !cfg.host.startsWith('[') ? `[${cfg.host}]` : cfg.host;
    return `http://${h}:${RTC_PORT}/${IPCAM[src]}/whep`;
  };
  const whepWhy = e => e && e.name === 'AbortError' ? 'no answer (video_relay.sh on the vehicle?)' : String(e && e.message || e);
  function rtcStart(src) {
    const hold = { pc: null, session: '', src, t0: now(), el: vrtc, live: () => rtc === hold, fail: rtcFail };
    rtc = hold;
    whepOpen(whepUrl(src), hold).catch(e => { if (rtc === hold) rtcFail(whepWhy(e)); });
  }
  function rtcWatch() {
    if (rtc) {
      if (now() - rtc.t0 > 8000 && now() - lastFrame > 4000) rtcFail('no picture');
      else if (vBase >= 3) {                 // the link got bad: the JPEG, which slows down with it
        rtcClose();
        rtcBackoff = now() + 20000;
        log('Video: slow link: JPEG over rosbridge');
        setCamera(cfg.cam);
      }
      return;
    }
    if (vBase <= 1) { if (!rtcOkSince) rtcOkSince = now(); } else rtcOkSince = 0;
    if (camTopic && rtcWanted(cfg.cam) && now() - rtcOkSince > 15000) setCamera(cfg.cam);   // back to H.264
  }
  if ('requestVideoFrameCallback' in HTMLVideoElement.prototype) {
    const onFrame = () => { if (rtc) { lastFrame = now(); vrtc.classList.add('on'); } vrtc.requestVideoFrameCallback(onFrame); };
    vrtc.requestVideoFrameCallback(onFrame);
  } else {
    let vt = -1;
    setInterval(() => { if (rtc && vrtc.currentTime !== vt) { vt = vrtc.currentTime; lastFrame = now(); vrtc.classList.add('on'); } }, 200);
  }

  /** The UGV's camera is the big picture (in DRONE the drone's may be: then the UGV's is in the second small window). */
  const mainCamOn = () => !(cfg.mode === 'drone' && DR() && DR().big());
  const topicOf = src => src === 'risk' ? cfg.riskTopic : src === 'imx900' ? cfg.topic : `/ugv/cam/${IPCAM[src]}/image_raw/compressed`;
  function setCamera(src) {
    ptzRelease();                  // a lens moving on the camera being left stops, before the camera changes
    cfg.cam = src;
    store.set('cam', src);
    ptzWatch();
    $$('#camtools button.lbl').forEach(b => setClass(b, 'active', b.dataset.v === src));
    $$('#set-cam button').forEach(b => setClass(b, 'on', b.dataset.v === src));
    if (camTopic) { rb.unsubscribe(camTopic); camTopic = ''; }
    rtcClose();
    rearApply();                   // the rear window leaves the camera the big picture takes, before that subscribes
    const img = $('#video');
    img.removeAttribute('src');
    lastFrame = -1e9;
    if (!mainCamOn()) return;      // DRONE, the drone's camera big: this one is in the small window (rearApply)
    if (rtcWanted(src)) { rtcStart(src); return; }
    // Otherwise JPEG over rosbridge like the rest: ipcam_node.py on the DGX decodes the IP cameras' H.264 (which
    // the desktop's window cannot play) and opens a camera only while something here subscribes to it.
    camTopic = topicOf(src);
    camCb = m => {
      if (typeof m.data === 'string') { img.src = 'data:image/jpeg;base64,' + m.data; lastFrame = now(); }
    };
    rb.subscribe(camTopic, 'sensor_msgs/msg/CompressedImage', camCb, vidMs());
  }
  $$('#set-cam button').forEach(b => { b.onclick = () => setCamera(b.dataset.v); });
  // The camera buttons change the source only, wherever the camera is shown (big, or in the small window);
  // the small window is what swaps big and small.
  $$('#camtools button.lbl').forEach(b => { b.onclick = () => {
    if (b.dataset.v === 'drone') { if (DR()) DR().showDrone(); return; }
    if (cfg.mode === 'drone' && DR() && DR().big()) { cfg.cam = b.dataset.v; DR().showUgv(); return; }
    setCamera(b.dataset.v);
  }; });
  function switchCamera() {
    if (cfg.mode === 'drone' && DR()) {          // DRONE: the drone's camera, then the UGV's, in turn
      if (DR().big()) { DR().showUgv(); toast(CAM_NAME[cfg.cam]); return; }
      if (CAMS.indexOf(cfg.cam) === CAMS.length - 1) { DR().showDrone(); toast('The drone\'s camera'); return; }
    }
    const next = CAMS[(CAMS.indexOf(cfg.cam) + 1) % CAMS.length];
    setCamera(next);
    toast(CAM_NAME[next]);
  }
  $('#btn-camswitch').onclick = switchCamera;

  // ---------------- the small camera windows beside the swap window (Settings: Camera windows) ----------------
  // How many cameras stream at once: 1 (the default since 2026-12-16, "after the rear window it got very laggy"): the
  // big picture only, the map in the swap window. 2: + a small window with the rear camera (the front one while the
  // rear one is big). 3: + one more (the zoom camera, or the next one not already shown). A camera never twice
  // (rosbridge keeps one subscription per topic). A tap on a window shows its camera big. Each gives way to the big
  // picture and to the sticks: H.264 when that plays here and the link is good, else a JPEG every REAR_MS[tier] ms
  // (slower than the big picture), and nothing on a link slower than 1 s ("SLOW LINK · PAUSED").
  const REAR_MS = [500, 1000, 2000];
  const CAM_SHORT = { front: 'FRONT', rear: 'REAR', zoom: 'ZOOM', imx900: 'IMX900', risk: 'RISK' };
  const EXTRA_ORDER = ['rear', 'front', 'zoom', 'imx900'];
  /** The camera small window k (0: the second window, 1: the third) shows, or '' for none. */
  function extraSrc(k) {
    if (cfg.camwin < k + 2) return '';
    // DRONE: the first one has the UGV's camera while the drone's is big (nothing while the UGV's is big: the drone
    // is in it then); no third one
    if (cfg.mode === 'drone') return k === 0 && !mainCamOn() ? cfg.cam : '';
    return EXTRA_ORDER.filter(c => c !== cfg.cam)[k] || '';
  }
  const extras = [2, 3].map((n, k) => ({ k, n, pip: $('#pip' + n), img: $(`#v${n}img`), rtcEl: $(`#v${n}rtc`),
    none: $(`#v${n}-none`), whyEl: $(`#v${n}-why`), nameEl: $(`#v${n}-name`),
    src: '', how: '', ms: 0, topic: '', rtc: null, last: -1e9, backoff: 0 }));
  function extraRtcClose(x) {
    const r = x.rtc;
    if (!r) return;
    x.rtc = null;
    try { if (r.pc) r.pc.close(); } catch (e) { /* closed */ }
    if (r.session) fetch(r.session, { method: 'DELETE' }).catch(() => { /* gone already */ });
    x.rtcEl.srcObject = null;
    x.rtcEl.classList.remove('on');
  }
  function extraStop(x) {
    if (x.topic) { rb.unsubscribe(x.topic); x.topic = ''; }
    extraRtcClose(x);
    x.img.removeAttribute('src');
    x.last = -1e9;
    x.src = ''; x.how = ''; x.ms = 0;
  }
  function extraFail(x, why) {
    if (!x.rtc) return;
    extraRtcClose(x);
    x.backoff = now() + 30000;
    log(`Camera window ${x.n}: H.264 (WebRTC) ${why}: JPEG for now`);
    x.how = '';
    extraApply(x);
  }
  // A window the layout does not show (no room: the third one beside an open mission panel on a phone or tablet;
  // the bottom row hidden) streams nothing.
  const extraWanted = x => rb.open && x.pip.offsetParent !== null ? extraSrc(x.k) : '';
  /** Start, stop or re-rate one small camera window for what is wanted now. Cheap when nothing changed. */
  function extraApply(x) {
    const src = extraWanted(x);
    const how = !src ? '' : H264 && cfg.rtc && IPCAM[src] && vBase <= 1 && now() > x.backoff ? 'rtc' : vBase >= 3 ? 'paused' : 'jpeg';
    const ms = how === 'jpeg' ? REAR_MS[Math.min(vTier + x.k, REAR_MS.length - 1)] : 0;
    if (src === x.src && how === x.how && ms === x.ms) return;
    if (!(src === x.src && how === x.how)) extraStop(x);     // else only the rate changes
    x.src = src; x.how = how; x.ms = ms;
    setText(x.nameEl, CAM_SHORT[src] || 'CAMERA');
    x.pip.title = cfg.mode === 'drone' ? 'The UGV\'s camera. Tap: show it big (the drone\'s goes small)'
      : `${CAM_NAME[src] || 'A camera'}. Tap: show it as the camera`;
    if (how === 'rtc') {
      const hold = { pc: null, session: '', src, t0: now(), el: x.rtcEl, live: () => x.rtc === hold, fail: why => extraFail(x, why) };
      x.rtc = hold;
      whepOpen(whepUrl(src), hold).catch(e => { if (x.rtc === hold) extraFail(x, whepWhy(e)); });
    } else if (how === 'jpeg') {
      x.topic = topicOf(src);
      rb.subscribe(x.topic, 'sensor_msgs/msg/CompressedImage', m => {
        if (typeof m.data === 'string') { x.img.src = 'data:image/jpeg;base64,' + m.data; x.last = now(); }
      }, ms);
    }
  }
  /** Every small camera window: first those that leave a camera, then those that take one (one subscription a topic). */
  function rearApply() {
    for (const x of extras) if (x.src && x.src !== extraWanted(x)) extraStop(x);
    extras.forEach(extraApply);
  }
  function rearWatch() {
    for (const x of extras) {
      const r = x.rtc;
      if (r && now() - r.t0 > 8000 && now() - x.last > 4000) extraFail(x, 'no picture');
    }
    rearApply();
  }
  for (const x of extras) {
    if ('requestVideoFrameCallback' in HTMLVideoElement.prototype) {
      const onFrame = () => { if (x.rtc) { x.last = now(); x.rtcEl.classList.add('on'); } x.rtcEl.requestVideoFrameCallback(onFrame); };
      x.rtcEl.requestVideoFrameCallback(onFrame);
    } else {
      let vt = -1;
      setInterval(() => { if (x.rtc && x.rtcEl.currentTime !== vt) { vt = x.rtcEl.currentTime; x.last = now(); x.rtcEl.classList.add('on'); } }, 200);
    }
    x.pip.onclick = () => {
      if (cfg.mode === 'drone' && DR()) { if (x.k === 0) DR().swap(); return; }   // DRONE: the drone's and the UGV's camera swap
      const src = x.src || extraSrc(x.k);
      if (!src) return;
      setCamera(src);
      toast(CAM_NAME[src]);
    };
  }

  // ---------------- the zoom camera's lens (ipcam_node.py on the vehicle, ptz: true in config/ipcams.yaml) ----------------
  // Held = moving: a held button or key goes out every 200 ms, its release once; the vehicle stops the lens 1 s after
  // the last one (a link that drops), the camera by itself 2 s after. Measured on the vehicle's zoom camera
  // (2026-12-09): one zoom speed, whatever is asked; no position reported (its picture shows the factor, "AF 13X");
  // focus NEAR / FAR switch it to manual focus (MF), and the next zoom gives back its autofocus (AF).
  const PTZ = { zoom: 'zoom' };            // the console's camera -> its ipcam name, for the cameras with a lens
  const FOCUS_SPEED = 0.5;
  const PTZKEY = { Equal: { zoom: 1 }, NumpadAdd: { zoom: 1 }, Minus: { zoom: -1 }, NumpadSubtract: { zoom: -1 },
    BracketLeft: { focus: -FOCUS_SPEED }, BracketRight: { focus: FOCUS_SPEED } };
  let ptzHeld = null, ptzTimer = null, ptzWheel = null, ptzTopic = '', ptzS = null, ptzSt = -1e9, ptzSince = -1e9;
  const ptzName = () => PTZ[cfg.cam] || '';
  const ptzFresh = () => rb.open && !!ptzS && now() - ptzSt < 2000;
  const ptzBad = () => ptzFresh() && ptzS.state !== 'idle' && !ptzS.ok;     // idle: not logged in yet, nothing wrong
  const ptzWhy = () => `Zoom camera: ${ptzS.state}${ptzS.error ? ` (${String(ptzS.error).slice(0, 170)})` : ''}`;
  function ptzWatch() {                     // the lens's state, while its camera is shown
    const t = PTZ[cfg.cam] ? `/ugv/cam/${PTZ[cfg.cam]}/ptz/state` : '';
    if (t === ptzTopic) return;
    if (ptzTopic) rb.unsubscribe(ptzTopic);
    ptzTopic = t; ptzS = null; ptzSince = now();
    if (t) rb.subscribe(t, STR, m => { try { ptzS = JSON.parse(m.data); ptzSt = now(); } catch (e) { /* bad message */ } });
    setClass(app, 'ptzcam', !!t);
  }
  function ptzSend(cmd) {
    const n = ptzName();
    return !!n && rb.publish(`/ugv/cam/${n}/ptz/command`, STR, { data: JSON.stringify(cmd) });
  }
  function ptzReady() {
    if (!rb.open) { toast('Not connected to the vehicle.', 'bad'); return false; }
    if (ptzBad()) toast(ptzWhy(), 'bad');
    else if (!ptzFresh() && now() - ptzSince > 4000) toast('No zoom control on the vehicle: restart ipcams.sh there.', 'bad');
    return true;
  }
  function ptzHold(cmd) {
    if (!ptzName() || !canDrive() || !ptzReady()) return;
    ptzHeld = cmd;
    ptzSend(cmd);
    clearInterval(ptzTimer);
    ptzTimer = setInterval(() => { if (ptzHeld) ptzSend(ptzHeld); }, 200);
    ptzShow();
  }
  function ptzRelease() {
    clearTimeout(ptzWheel); ptzWheel = null;
    if (!ptzHeld) return;
    const k = 'zoom' in ptzHeld ? 'zoom' : 'focus';
    ptzHeld = null;
    clearInterval(ptzTimer); ptzTimer = null;
    ptzSend({ [k]: 0 });
    ptzShow();
  }
  function ptzWide() {
    if (!ptzName() || !canDrive() || !ptzReady()) return;
    ptzRelease();
    ptzSend({ wide: true });
  }
  /** The pad: what is held lit, the camera's "all the way out" while it runs, a gauge only for a camera that reports a position. */
  function ptzShow() {
    // Advertised before the first press (and again after a reconnect): what a new publisher sends before the
    // vehicle's node has matched it is lost, and the first press would do nothing for a moment.
    if (ptzName() && rb.open) rb.advertise(`/ugv/cam/${ptzName()}/ptz/command`, STR);
    const s = ptzFresh() ? ptzS : null, h = ptzHeld || {};
    setClass($('#zoompad'), 'off', !rb.open || ptzBad());
    $$('#zoompad [data-zoom]').forEach(b => setClass(b, 'on', h.zoom === +b.dataset.zoom));
    $$('#zoompad [data-focus]').forEach(b => setClass(b, 'on', Math.sign(h.focus || 0) === +b.dataset.focus));
    setClass($('#zp-wide'), 'on', !!(s && s.wide));
    const g = $('#zp-gauge'), z = s && isNum(s.zoom) ? s.zoom : null;
    g.hidden = z === null;
    if (z !== null) $('i', g).style.height = Math.round(Math.max(0, Math.min(1, z)) * 100) + '%';
  }
  $$('#zoompad [data-zoom], #zoompad [data-focus]').forEach(b => {
    b.addEventListener('pointerdown', e => {
      e.preventDefault();
      try { b.setPointerCapture(e.pointerId); } catch (x) { /* no capture: the release still comes as pointerup */ }
      ptzHold(b.dataset.zoom ? { zoom: +b.dataset.zoom } : { focus: +b.dataset.focus * FOCUS_SPEED });
    });
    for (const ev of ['pointerup', 'pointercancel', 'lostpointercapture']) b.addEventListener(ev, ptzRelease);
  });
  $('#zp-wide').onclick = ptzWide;
  window.addEventListener('keydown', e => {
    if (!ptzName() || !mainCamOn() || (e.target && e.target.tagName === 'INPUT')) return;
    const wide = e.code === 'Digit0' || e.code === 'Numpad0';
    if (!PTZKEY[e.code] && !wide) return;
    e.preventDefault();
    if (e.repeat) return;                   // held: the timer repeats it, not the keyboard
    if (wide) ptzWide(); else ptzHold(PTZKEY[e.code]);
  });
  window.addEventListener('keyup', e => { if (PTZKEY[e.code]) ptzRelease(); });
  window.addEventListener('blur', ptzRelease);
  // The mouse wheel over the big picture: up zooms in, down out, for as long as it turns.
  $('#videowrap').addEventListener('wheel', e => {
    if (!ptzName() || main !== 'video' || !mainCamOn() || !e.deltaY) return;
    e.preventDefault();
    const z = e.deltaY < 0 ? 1 : -1;
    if (!ptzHeld || ptzHeld.zoom !== z) ptzHold({ zoom: z });
    clearTimeout(ptzWheel);
    ptzWheel = setTimeout(ptzRelease, 250);
  }, { passive: false });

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
    // the UGV, named (the drones are D1 and D2: drone.js)
    vehMk = L.marker(PINDAD, { interactive: false, zIndexOffset: 1000,
      icon: L.divIcon({ className: '', html: '<div class="mk-fleet mk-ugv" style="--c:#2ee6a6"><svg viewBox="0 0 40 40"><use href="#i-arrow"/></svg><b>UGV</b></div>', iconSize: [36, 36], iconAnchor: [18, 18] }) });
    homeMk = L.marker(PINDAD, { interactive: false, icon: L.divIcon({ className: '', html: '<div class="mk-home">H</div>', iconSize: [24, 24], iconAnchor: [12, 12] }) });
    subMk = L.marker(PINDAD, { interactive: false, zIndexOffset: 900, icon: L.divIcon({ className: '', html: '<div class="mk-sub"></div>', iconSize: [26, 26], iconAnchor: [13, 13] }) });
    segLayer = L.layerGroup().addTo(map);
    wpLayer = L.layerGroup().addTo(map);
    trail = L.polyline([], { color: '#2ee6a6', weight: 3, opacity: 0.85 }).addTo(map);
    if (store.get('trailCut', false)) trail.setLatLngs(store.get('trailSince', []));
    pathLine = L.polyline([], { color: '#c084fc', weight: 3, opacity: 0.95, dashArray: '6 6' }).addTo(map);
    planLine = L.polyline([], { color: '#ffffff', weight: 2.5, opacity: 0.9, dashArray: '7 7' }).addTo(map);
    L.control.scale({ imperial: false, position: 'bottomleft' }).addTo(map);
    map.on('click', e => { if (cal) { calTap(e.latlng); return; } if (cfg.mode === 'auto' && main === 'map') addPoint(e.latlng); });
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
    if (cfg.mode === 'drone' && DR()) { DR().follow(); return; }   // DRONE: the drone flown
    if (cal) { calPlace(true); return; }                           // the calibration: the UGV back in its ring
    follow = true;
    setClass($('#mt-follow'), 'active', true);
    const v = missionFresh() && M.vehicle;
    if (v && v.fix) map.setView([v.lat, v.lon], Math.max(map.getZoom(), 17)); else toast('No vehicle position yet.');
  };
  // Clear the trail (2026-12-16): the path driven goes from the map, here; from then on the map draws the path driven
  // since, from the vehicle's position (kept across a reload). The vehicle keeps its whole trail: Home (rth) still
  // drives back along it. In DRONE mode the drone's trail goes as well.
  let trailCut = store.get('trailCut', false), trailSince = store.get('trailSince', []);
  function trailTick(v) {
    if (!trailCut || !v || !v.fix) return;
    const ll = [+v.lat.toFixed(7), +v.lon.toFixed(7)], last = trailSince[trailSince.length - 1];
    if (last && haversine(last, ll) < 2) return;
    trailSince.push(ll);
    if (trailSince.length > 5000) trailSince.shift();
    trail.setLatLngs(trailSince);
    store.set('trailSince', trailSince);                  // a few a second at most: moved 2 m or more
  }
  $('#mt-clear').onclick = $('#pt-trail').onclick = () => {
    trailCut = true; trailSince = [];
    store.set('trailCut', true); store.set('trailSince', []);
    trail.setLatLngs([]);
    if (DR()) DR().clearTrail();
    toast('Trail cleared from the map: it draws again from here. (The vehicle keeps its own, for Home.)', 'ok');
  };

  // ---------------- heading calibration (2026-12-17) ----------------
  // Required before AUTONOMOUS drives: the operator says where the UGV really points. The amber arrow on the map is
  // turned by dragging round the circle about the UGV, or by tapping a spot straight ahead of it (the camera window
  // shows its front). Calibrate sends that true heading on /ugv/fcu/mag_cal_yaw: ugv_fcu calibrates the V6X's
  // compass to it (PX4's fixed-heading calibration, ugv_fcu/compass.py), and the mission node checks that the heading
  // then reads it (ugv_mission/heading_cal.py, its status' heading_cal) and refuses start / resume / rth until it
  // has. With an older mission node (no heading_cal in its status) this console checks the heading itself, and
  // keeps that for HCAL_LOCAL_MS.
  const HCAL_TOPIC = '/ugv/fcu/mag_cal_yaw', HCAL_TOL = 10, HCAL_HOLD = 1500, HCAL_TIMEOUT = 30000, HCAL_LOCAL_MS = 6 * 3600e3;
  let hcalLocal = store.get('hcal', null);   // this console's own check: { state, yaw, t0, tOk, err, heading, why }
  let Mhc = null;                            // the vehicle's last heading_cal (kept through a short link drop)
  let cal = null;                            // the calibration open on the map: { yaw, phase: edit|sent|ok|failed, ... }
  let ringMk = null, chipMk = null, chipKind = '';
  const wrap360 = d => ((d % 360) + 360) % 360;
  const angDiff = (a, b) => wrap360(a - b + 180) - 180;          // a - b, -180..180
  const deg3 = d => isNum(d) ? String(Math.round(wrap360(d)) % 360).padStart(3, '0') + '°' : NO;
  function bearingTo(a, b) {
    const p1 = a[0] * Math.PI / 180, p2 = b[0] * Math.PI / 180, dl = (b[1] - a[1]) * Math.PI / 180;
    return wrap360(Math.atan2(Math.sin(dl) * Math.cos(p2), Math.cos(p1) * Math.sin(p2) - Math.sin(p1) * Math.cos(p2) * Math.cos(dl)) * 180 / Math.PI);
  }
  function hcalStatus() {
    if (missionFresh() ? M.heading_cal : Mhc) return missionFresh() ? M.heading_cal : Mhc;
    const h = hcalLocal;
    if (!h) return { state: 'none', required: true, local: true };
    const old = h.state === 'ok' && Date.now() - h.tOk > HCAL_LOCAL_MS;
    return { state: old ? 'expired' : h.state, required: true, yaw: h.yaw, err: h.err, heading: h.heading, why: h.why || '',
      age_s: h.tOk ? Math.round((Date.now() - h.tOk) / 1000) : null, local: true };
  }
  const hcalOk = () => { const s = hcalStatus(); return !s.required || s.state === 'ok'; };
  const ago = s => !isNum(s) ? '' : s < 90 ? 'just now' : s < 5400 ? `${Math.round(s / 60)} min ago` : `${(s / 3600).toFixed(1)} h ago`;
  /** Start, Resume, Home: true (and says so, and opens the calibration) while the heading is not calibrated. */
  function needHcal() {
    if (hcalOk()) return false;
    const s = hcalStatus();
    toast(s.state === 'checking' ? 'The heading calibration is still being checked: a moment.'
      : s.state === 'failed' ? `The heading calibration failed (${s.why || 'the compass did not follow'}): calibrate again.`
      : s.state === 'expired' ? 'The heading calibration is too old: calibrate again.'
      : 'Calibrate the heading first: turn the arrow to where the UGV points.', 'bad');
    if (s.state !== 'checking') calOpen();
    return true;
  }
  // this console's own check (an older mission node)
  function hcalLocalTick() {
    const h = hcalLocal;
    if (!h || h.state !== 'checking') return;
    const v = missionFresh() && M.vehicle, hd = v && isNum(v.heading) ? wrap360(v.heading) : null, t = Date.now(), was = h.state;
    if (hd != null) {
      h.heading = hd; h.err = angDiff(hd, h.yaw);
      if (Math.abs(h.err) <= HCAL_TOL) {
        h.inSince = h.inSince || t;
        if (t - h.inSince >= HCAL_HOLD) { h.state = 'ok'; h.tOk = t; }
      } else h.inSince = 0;
    }
    if (h.state === 'checking' && !(hd != null && Math.abs(h.err) <= HCAL_TOL) && t - h.t0 > HCAL_TIMEOUT) {
      h.state = 'failed';
      h.why = hd != null ? `the compass still reads ${Math.round(hd)}°, not ${Math.round(h.yaw)}°` : 'no compass heading (is the V6X connected?)';
    }
    if (h.state !== was) store.set('hcal', h);
  }

  function calOpen() {
    if (cfg.mode !== 'auto' || !canDrive()) return;
    if (!rb.open) { toast('Not connected to the vehicle.', 'bad'); return; }
    const v = missionFresh() && M.vehicle;
    if (!v || !v.fix) { toast('No GPS fix yet: the calibration needs the UGV on the map (and the V6X its position).', 'bad'); return; }
    if (['RUNNING', 'STARTING'].includes(missionState())) { toast('A mission is running: pause or stop it first. Calibrate with the UGV standing still.', 'bad'); return; }
    if (ov) { toast('Finish the override first (Resume AUTO or Hold), then calibrate.', 'bad'); return; }
    if (cal) { calPlace(true); return; }
    cal = { yaw: Math.round(wrap360(isNum(v.heading) ? v.heading : 0)) % 360, phase: 'edit', t: 0, tries: 0, acked: false, why: '' };
    setClass(app, 'hcal-on', true);
    if (main !== 'map') setMain('map');
    requestAnimationFrame(() => requestAnimationFrame(() => { layout(); calPlace(true); render(); }));   // the camera window moved
  }
  function calClose() {
    cal = null;
    setClass(app, 'hcal-on', false);
    if (ringMk) { ringMk.remove(); ringMk = null; }
    requestAnimationFrame(layout);
    render();
  }
  /** The ring round the UGV, in the space the card and the camera window leave; center: the map moved to put the UGV there. */
  function calPlace(center) {
    if (!cal || !map) return;
    const v = missionFresh() && M.vehicle;
    if (!v || !v.fix) return;
    const W = innerWidth, H = innerHeight, card = $('#hcal').getBoundingClientRect(), pip = $('#pip').getBoundingClientRect();
    const right = card.width && card.left > W / 2 ? card.left - 8 : W;
    const top = Math.max($('#toolbar').getBoundingClientRect().bottom, $('#tape').getBoundingClientRect().bottom) + 6;
    const bottom = pip.height && pip.top > H / 2 && pip.left < right ? pip.top - 6 : H - 8;
    const cx = right / 2, cy = (top + bottom) / 2;
    const R = Math.round(Math.max(64, Math.min(130, (bottom - top) / 2, cx - 12)));
    const ll = [v.lat, v.lon];
    if (center) {
      const z = Math.max(map.getZoom(), 19), mr = $('#map').getBoundingClientRect(), size = map.getSize();
      const off = L.point(size.x / 2 - (cx - mr.left), size.y / 2 - (cy - mr.top));
      map.setView(map.unproject(map.project(ll, z).add(off), z), z, { animate: false });
    }
    if (ringMk && ringMk.R === R) { ringMk.setLatLng(ll); return; }
    if (ringMk) ringMk.remove();
    ringMk = L.marker(ll, { interactive: false, keyboard: false, zIndexOffset: 900,
      icon: L.divIcon({ className: 'hcal-ring', html: ringSvg(), iconSize: [2 * R, 2 * R], iconAnchor: [R, R] }) }).addTo(map);
    ringMk.R = R;
    ringBind(ringMk.getElement());
    calRender();
  }
  function ringSvg() {
    let t = '';
    for (let d = 0; d < 360; d += 10) t += `<line y1="${d % 30 ? -93 : -97}" y2="-88" transform="rotate(${d})"/>`;
    const lab = (s, d) => `<text transform="rotate(${d}) translate(0 -77) rotate(${-d})" dy="4"${s === 'N' ? ' class="n"' : ''}>${s}</text>`;
    return `<svg viewBox="-100 -100 200 200"><circle class="band" r="85"/><circle class="edge" r="99"/><circle class="edge" r="70"/>
      <g class="ticks">${t}</g>${lab('N', 0)}${lab('E', 90)}${lab('S', 180)}${lab('W', 270)}
      <g class="now"><path d="M0 -70 6 -60 -6 -60z"/></g>
      <g class="set"><line y1="-24" y2="-64"/><circle cy="-85" r="13"/><path class="hd" d="M0 -95 7 -82 0 -85 -7 -82z"/></g></svg>`;
  }
  function ringBind(el) {
    const svg = el && el.querySelector('svg');
    if (!svg) return;
    L.DomEvent.disableClickPropagation(el);
    L.DomEvent.disableScrollPropagation(el);
    let pid = null;
    const at = e => {
      const b = svg.getBoundingClientRect(), dx = e.clientX - (b.left + b.width / 2), dy = e.clientY - (b.top + b.height / 2);
      if (Math.hypot(dx, dy) > b.width * 0.08) calSet(Math.atan2(dx, -dy) * 180 / Math.PI);   // the very middle: no direction
    };
    svg.addEventListener('pointerdown', e => {
      if (!cal || cal.phase === 'sent' || pid !== null) return;
      e.stopPropagation(); e.preventDefault();
      pid = e.pointerId; svg.setPointerCapture(pid); svg.classList.add('drag'); at(e);
    });
    svg.addEventListener('pointermove', e => { if (e.pointerId === pid) at(e); });
    const end = e => { if (e.pointerId !== pid) return; pid = null; svg.classList.remove('drag'); };
    ['pointerup', 'pointercancel', 'lostpointercapture'].forEach(k => svg.addEventListener(k, end));
  }
  function calSet(d) {
    if (!cal || cal.phase === 'sent') return;
    cal.yaw = Math.round(wrap360(d)) % 360;
    cal.phase = 'edit';
    calRender();
  }
  function calTap(ll) {
    const v = missionFresh() && M.vehicle;
    if (v && v.fix && haversine([v.lat, v.lon], [ll.lat, ll.lng]) > 1) calSet(bearingTo([v.lat, v.lon], [ll.lat, ll.lng]));
  }
  function calApply() {
    if (!cal || cal.phase === 'sent' || !canDrive()) return;
    const v = missionFresh() && M.vehicle;
    if (!rb.open) { toast('Not connected to the vehicle.', 'bad'); return; }
    if (!v || !v.fix) { toast('No GPS fix: the V6X needs its position to calibrate.', 'bad'); return; }
    if (['RUNNING', 'STARTING'].includes(missionState())) { toast('A mission is running: pause or stop it first.', 'bad'); return; }
    if (isNum(v.speed) && Math.abs(v.speed) > 0.3) { toast('The UGV is moving: stop it first, then calibrate.', 'bad'); return; }
    Object.assign(cal, { phase: 'sent', t: now(), t0: now(), tries: 1, acked: false, why: '' });
    rb.publish(HCAL_TOPIC, 'std_msgs/msg/Float64', { data: cal.yaw });
    if (!(missionFresh() && M.heading_cal)) {             // an older mission node: this console checks
      hcalLocal = { state: 'checking', yaw: cal.yaw, t0: Date.now(), tOk: 0, err: null, heading: null, why: '', inSince: 0 };
      store.set('hcal', hcalLocal);
    }
    log(`heading calibration: ${deg3(cal.yaw)} sent (${HCAL_TOPIC})`);
    calRender();
  }
  /** After Calibrate: the vehicle's answer (its heading_cal, or this console's own check). */
  function calTrack() {
    if (!cal || cal.phase !== 'sent') return;
    const s = hcalStatus(), dt = now() - cal.t;
    const mine = isNum(s.yaw) && Math.abs(angDiff(s.yaw, cal.yaw)) < 0.6;
    if (mine && s.state === 'checking') cal.acked = true;
    if (cal.acked && mine && s.state === 'ok') {
      cal.phase = 'ok'; cal.tDone = now();
      toast(`Heading calibrated: the compass reads ${deg3(isNum(s.heading) ? s.heading : cal.yaw)} (set ${deg3(cal.yaw)}). AUTONOMOUS can start.`, 'ok');
    } else if (cal.acked && mine && s.state === 'failed') {
      cal.phase = 'failed'; cal.why = s.why || 'the compass did not follow';
    } else if (s.local ? cal.tries < 2 && dt > 1000 : !cal.acked && dt > 2000 && cal.tries < 2) {
      cal.tries++; cal.t = now();                            // once more: a first message can be lost on a new link
      rb.publish(HCAL_TOPIC, 'std_msgs/msg/Float64', { data: cal.yaw });
    } else if (!s.local && !cal.acked && now() - cal.t0 > 5000) {
      cal.phase = 'failed'; cal.why = 'the vehicle did not take it (is the mission node running?)';
    }
  }
  function calRender() {
    if (!cal) return;
    calTrack();
    if (cal.phase === 'ok' && now() - cal.tDone > 2500) { calClose(); return; }
    const v = missionFresh() && M.vehicle, hd = v && isNum(v.heading) ? wrap360(v.heading) : null;
    if (v && v.fix && ringMk) ringMk.setLatLng([v.lat, v.lon]);
    const el = ringMk && ringMk.getElement();
    if (el) {
      const g = el.querySelector('.set'), n = el.querySelector('.now');
      g.setAttribute('transform', `rotate(${cal.yaw})`);
      n.setAttribute('transform', `rotate(${hd == null ? 0 : hd})`);
      setClass(n, 'gone', hd == null);
      setClass(el, 'sent', cal.phase === 'sent');
    }
    const s = hcalStatus(), off = hd == null ? null : angDiff(cal.yaw, hd);
    setText($('#hc-set'), deg3(cal.yaw) + ' ' + CARD[Math.round(cal.yaw / 45) % 8]);
    setText($('#hc-now'), hd == null ? NO : deg3(hd));
    setText($('#hc-off'), off == null ? NO : (off > 0 ? '+' : off < 0 ? '−' : '') + Math.abs(Math.round(off)) + '°');
    const st = $('#hc-state'), ok = hcalOk();
    setText(st, cal.phase === 'sent' ? 'CHECKING' : cal.phase === 'ok' ? 'DONE' : cal.phase === 'failed' ? 'FAILED' : ok ? 'CALIBRATED' : 'REQUIRED');
    st.className = 'pstate ' + ({ sent: 'warn', ok: 'ok', failed: 'bad' }[cal.phase] || (ok ? 'ok' : 'warn'));
    const msg = cal.phase === 'sent' ? `Calibrating: the compass should read ${deg3(cal.yaw)}…${s.fcu ? ` (${s.fcu})` : ''}`
      : cal.phase === 'ok' ? `Calibrated: the compass reads ${deg3(isNum(s.heading) ? s.heading : hd)}. AUTONOMOUS can start.`
      : cal.phase === 'failed' ? `Not calibrated: ${cal.why}. Turn the arrow again if need be, then Calibrate.`
      : !rb.open ? 'No link to the vehicle.'
      : !missionFresh() ? 'No mission node on the vehicle (autonomy.sh): it checks the calibration.'
      : hd == null ? 'No compass heading from the vehicle: is the V6X connected?'
      : ok && isNum(s.yaw) ? `Calibrated ${ago(s.age_s)} at ${deg3(s.yaw)}. Calibrate again if the UGV does not point where the compass says.`
      : 'Required before AUTONOMOUS drives. Then Calibrate: the V6X sets its compass to the arrow.';
    setText($('#hc-msg'), msg);
    const box = $('#hc-status');
    setClass(box, 'ok', cal.phase === 'ok');
    setClass(box, 'bad', cal.phase === 'failed' || (cal.phase === 'edit' && hd == null));
    setClass(box, 'busy', cal.phase === 'sent');
    setClass($('#hc-apply'), 'off', cal.phase === 'sent' || cal.phase === 'ok');
    setText($('#hc-apply span'), cal.phase === 'failed' ? 'Try again' : 'Calibrate');
    setText($('#hc-cancel'), cal.phase === 'ok' ? 'Close' : 'Cancel');
    $$('.hcfine button').forEach(b => setClass(b, 'off', cal.phase === 'sent'));
  }
  $('#hc-x').onclick = $('#hc-cancel').onclick = () => calClose();
  $('#hc-apply').onclick = () => calApply();
  $$('.hcfine button[data-d]').forEach(b => { b.onclick = () => { if (cal) calSet(cal.yaw + +b.dataset.d); }; });
  $('#hc-reset').onclick = () => { const v = missionFresh() && M.vehicle; if (cal && v && isNum(v.heading)) calSet(v.heading); };
  $('#p-hcal-b').onclick = () => calOpen();
  $('#warnings').addEventListener('click', e => { if (e.target.closest('.act-hcal')) calOpen(); });
  window.addEventListener('resize', () => { if (cal) requestAnimationFrame(() => calPlace(true)); });
  window.addEventListener('keydown', e => { if (cal && e.key === 'Escape') calClose(); });
  /** Every render: the chip at the UGV (CALIBRATE until done; then a small compass to do it again), the panel's row. */
  function hcalTick(v) {
    hcalLocalTick();
    if (missionFresh() && M.heading_cal) Mhc = M.heading_cal;
    const s = hcalStatus(), ok = hcalOk(), auto = cfg.mode === 'auto';
    if (cal) calRender();
    // the chip under the UGV on the map
    const want = map && auto && main === 'map' && !cal && v && v.fix && rb.open ? (ok ? 'ok' : 'need') : '';
    if (want !== chipKind) {
      chipKind = want;
      if (chipMk) { chipMk.remove(); chipMk = null; }
      if (want) {
        const html = want === 'need' ? `<button class="hcal-chip need" title="Calibrate the heading: required before AUTONOMOUS drives">${icon('i-compass')}<b>CALIBRATE</b></button>`
          : `<button class="hcal-chip" title="Heading calibrated: tap to calibrate again">${icon('i-compass')}</button>`;
        const w = want === 'need' ? 108 : 30;
        chipMk = L.marker([v.lat, v.lon], { keyboard: false, zIndexOffset: 1100,
          icon: L.divIcon({ className: '', html, iconSize: [w, 30], iconAnchor: [w / 2, -20] }) }).addTo(map);
        chipMk.on('click', () => calOpen());
      }
    }
    if (chipMk && v && v.fix) chipMk.setLatLng([v.lat, v.lon]);
    // Start (and the panel's): a compass on it while it would be refused
    setClass($('#act-start'), 'need-cal', auto && $('#act-start').dataset.k !== 'pause' && !ok);
    setClass($('#p-start'), 'need-cal', auto && !ok);
    const row = $('#p-hcal');
    setText($('#p-hcal-t'), !s.required ? 'Heading from the GPS track: no calibration needed'
      : s.state === 'ok' ? `Heading calibrated ${ago(s.age_s)}${isNum(s.yaw) ? ` · ${deg3(s.yaw)}` : ''}`
      : s.state === 'checking' ? 'Heading: checking the calibration…'
      : s.state === 'failed' ? 'Heading calibration failed: again'
      : s.state === 'expired' ? 'Heading calibration too old: again'
      : 'Heading not calibrated: required before Start');
    row.className = 'hcrow ' + (!s.required || s.state === 'ok' ? 'ok' : s.state === 'checking' ? '' : 'warn');
    setText($('#p-hcal-b'), s.state === 'ok' || !s.required ? 'Again' : 'Calibrate');
  }

  function fitRoute() {
    const pts = [];
    if (G && G.route) pts.push(...G.route);
    plan.forEach(p => pts.push(p));
    const v = missionFresh() && M.vehicle;
    if (v && v.fix) pts.push([v.lat, v.lon]);
    if (pts.length > 1) map.fitBounds(L.latLngBounds(pts), { padding: [60, 60], maxZoom: 18 });
    else toast('Nothing to show yet: add points on the map.');
  }
  $('#mt-fit').onclick = () => (cfg.mode === 'drone' && DR() ? DR().fit() : fitRoute()); $('#pt-fit').onclick = fitRoute;
  $('#mt-search').onclick = () => { if (DR()) DR().search(); };

  // KML in: a file's points (Google Earth / My Maps placemarks, a GCS's waypoints, or a route this vehicle saved
  // in outputs/missions/) become the mission's points, in the file's order; if it has no points, the vertices of
  // its first line. Plan route then plans through them. (KML out: the vehicle writes every planned route.)
  function kmlPoints(text) {
    const doc = new DOMParser().parseFromString(text, 'application/xml');
    if (doc.getElementsByTagName('parsererror').length) throw new Error('not a KML file');
    const parse = s => (s || '').trim().split(/\s+/).map(t => t.split(',').map(Number))
      .filter(f => f.length >= 2 && isFinite(f[0]) && isFinite(f[1]) && Math.abs(f[1]) <= 90 && Math.abs(f[0]) <= 180)
      .map(f => [+f[1].toFixed(7), +f[0].toFixed(7)]);
    const pts = [], line = [];
    for (const c of doc.getElementsByTagNameNS('*', 'coordinates')) {
      const parent = c.parentNode ? c.parentNode.localName : '';
      if (parent === 'Point') pts.push(...parse(c.textContent).slice(0, 1));
      else if (parent === 'LineString' && !line.length) line.push(...parse(c.textContent));
    }
    return pts.length ? pts : line;
  }
  $('#pt-kml').onclick = () => { if (canDrive()) $('#kml-file').click(); };
  $('#kml-file').onchange = e => {
    const f = e.target.files && e.target.files[0];
    e.target.value = '';
    if (!f) return;
    f.text().then(text => {
      const pts = kmlPoints(text);
      if (!pts.length) { toast(`${f.name}: no points in it`, 'bad'); return; }
      plan = pts; savePlan();
      if (!['RUNNING', 'STARTING', 'PAUSED'].includes(missionState())) missionCmd('clear', null, true);
      drawPlan(); fitRoute();
      toast(`${pts.length} points from ${f.name}. Plan route plans through them.`, 'ok');
    }).catch(err => toast(`${f.name}: ${err.message}`, 'bad'));
  };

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
  // The toolbar fits whatever the width, the E-STOP always on the screen (2026-12-22: on tablets the D / S switch
  // and DRONE's parts pushed it off the right edge): app.css's fit1..fit7, one more at a time, until it is inside.
  function fitToolbar() {                        // a declaration: setMode() may call it before this line has run
    const FIT = ['fit1', 'fit2', 'fit3', 'fit4', 'fit5', 'fit6', 'fit7'];
    const tb = $('#toolbar'), es = $('#btn-estop');
    if (!tb || !es) return;
    const out = () => { const t = tb.getBoundingClientRect(), e = es.getBoundingClientRect(); return e.right > t.right + 0.5 || e.left < t.left; };
    const had = FIT.filter(c => tb.classList.contains(c)).length;
    tb.classList.remove(...FIT);
    let n = 0;
    while (n < FIT.length && out()) tb.classList.add(FIT[n++]);
    if (n !== had) tb.dataset.fit = String(n);
  }
  window.addEventListener('resize', fitToolbar);
  // at once when anything in it changes size (the status pill's text, DRONE's readouts); and once a second anyway
  if (window.ResizeObserver) {
    let fitQ = 0;
    const ro = new ResizeObserver(() => { if (!fitQ) fitQ = requestAnimationFrame(() => { fitQ = 0; fitToolbar(); }); });
    [...$('#toolbar').children].forEach(el => ro.observe(el));
  }
  setInterval(fitToolbar, 1000);
  if (document.fonts && document.fonts.ready) document.fonts.ready.then(fitToolbar);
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
    if (!trailCut) trail.setLatLngs(G.trail || []);      // cleared here: the trail since (trailTick), not the vehicle's
    if (G.home) { homeMk.setLatLng(G.home); if (!map.hasLayer(homeMk)) homeMk.addTo(map); }
  }

  // ---------------- the mission plan (autonomous) ----------------
  let plan = store.get('plan', []);
  function savePlan() { store.set('plan', plan); }
  function addPoint(ll) {
    if (!canDrive()) return;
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
      const mk = L.marker(p, { draggable: cfg.mode === 'auto' && isD(), zIndexOffset: 800,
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
    $$('#wplist button').forEach(b => { b.onclick = () => { if (!canDrive()) return; plan.splice(+b.dataset.i, 1); savePlan(); drawPlan(); }; });
  }
  function updatePlanLine() {
    const v = missionFresh() && M.vehicle;
    const pts = (cfg.fromVeh && v && v.fix ? [[v.lat, v.lon]] : []).concat(plan);
    planLine.setLatLngs(G && G.route && G.route.length ? [] : pts);
  }
  $('#pt-undo').onclick = () => { if (!canDrive()) return; plan.pop(); savePlan(); drawPlan(); };
  $('#pt-clear').onclick = () => { if (!canDrive()) return; plan = []; savePlan(); drawPlan(); missionCmd('clear', null, true); };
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
    if (!canDrive()) return;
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
  let settingsAt = -1e9;
  function openSettings() {
    settingsAt = now();
    $('#settings').classList.add('show'); $('#scrim').classList.add('show');
    const b = $('#log'); b.textContent = logLines.join('\n'); b.scrollTop = b.scrollHeight;
    hooks.settings.forEach(f => f());
  }
  function closeSettings() { $('#settings').classList.remove('show'); $('#scrim').classList.remove('show'); }
  $('#btn-settings').onclick = openSettings; $('#set-close').onclick = closeSettings;
  $('#scrim').onclick = () => { if (now() - settingsAt > 500) closeSettings(); };   // not by the tap that opened it
  $('#set-connect').onclick = () => connect($('#set-host').value);
  $('#cn-connect').onclick = () => connect($('#cn-host').value);
  $('#cn-host').addEventListener('keydown', e => { if (e.key === 'Enter') connect(e.target.value); });
  $('#set-host').addEventListener('keydown', e => { if (e.key === 'Enter') connect(e.target.value); });
  $('#cn-skip').onclick = () => $('#connect').classList.remove('show');
  const tgSticks = $('[data-key=sticks]');
  setClass(tgSticks, 'on', cfg.sticks); setClass(app, 'sticks-on', cfg.sticks);
  const tgRtc = $('[data-key=rtc]');
  setClass(tgRtc, 'on', cfg.rtc);
  tgRtc.onclick = () => { cfg.rtc = !cfg.rtc; store.set('rtc', cfg.rtc); setClass(tgRtc, 'on', cfg.rtc); rtcBackoff = 0; setCamera(cfg.cam); };
  $$('#set-camwin button').forEach(b => {
    setClass(b, 'on', +b.dataset.v === cfg.camwin);
    b.onclick = () => {
      cfg.camwin = +b.dataset.v; store.set('camwin', cfg.camwin);
      $$('#set-camwin button').forEach(x => setClass(x, 'on', x === b));
      render(); rearApply();
      requestAnimationFrame(layout);
      toast(cfg.camwin === 1 ? 'One camera: the big picture; the map in the small window.' : `${cfg.camwin} cameras at once: more data on the link.`);
    };
  });
  tgSticks.onclick = () => { cfg.sticks = !cfg.sticks; store.set('sticks', cfg.sticks); setClass(tgSticks, 'on', cfg.sticks); setClass(app, 'sticks-on', cfg.sticks); };
  $$('#set-scale button').forEach(b => {
    setClass(b, 'on', +b.dataset.v === cfg.scale);
    b.onclick = () => { cfg.scale = +b.dataset.v; store.set('thrScale', cfg.scale); $$('#set-scale button').forEach(x => setClass(x, 'on', x === b)); };
  });

  // ---------------- render, 5 times a second ----------------
  function render() {
    const w = who();
    setText($('#state-text'), w.text);
    $('#state-dot').className = 'dot ' + w.cls;
    roleRender();
    setText($('#ms-title'), w.title);
    setText($('#ms-text'), w.why);
    const t = T();
    setText($('#ms-teensy'), driveFresh() ? (t.connected ? `${(t.st || NO).toLowerCase()}${t.armed ? ', gear ' + (t.gear || NO) : ''}` : 'not found') : NO);
    // auto_teensy.cpp (RE_UGV_UART/combined): no remote; the Teensy holds a speed with its PID
    const noRemote = t.fw === 'auto', pid = t.pid || {};
    setText($('#ms-radio'), driveFresh() && t.connected ? (noRemote ? 'none: the DGX drives (auto_teensy)' : t.rx ? 'up' + rfDetail(t) : remoteWhy(t) + rfDetail(t)) : NO);
    setText($('#ms-cap'), driveFresh() && t.connected ? (noRemote
      ? `PID ${pid.mode || NO}: target ${pid.tgt || NO} km/h, measured ${pid.kmh || NO} km/h, throttle ${t.thr}% (max ${t.hlim}%)`
      : `remote ${t.lim}% · DGX ${t.hlim}% · steering ${t.hsteer}%` +
        // auto_rf_teensy.cpp (2026-12-22): the sticks' (console and remote) speed limit, and its throttle ceiling now
        (isNum(t.vmax) ? ` · sticks ≤ ${t.vmax} km/h (throttle ≤ ${Math.round(t.gcap)}%)` : '') +
        (isNum(D.auto_max_kmh) ? ` · AUTO ≤ ${D.auto_max_kmh} km/h` : '')) : NO);
    setText($('#ms-auto'), driveFresh() ? (D.auto_ready ? 'ready' : (D.auto_problems || []).join('; ') || NO) : NO);
    setText($('#ms-mission'), missionFresh() ? `${M.state.toLowerCase()} · ${M.message}` : NO);
    let bus = NO;
    if (busFresh() && !busOk()) bus = `${V.bus}${V.port ? ' · ' + V.port : ''}`;
    else if (busOk()) {
      const part = [V.gear ? 'gear ' + V.gear : '', isNum(V.speed_kmh) ? Math.round(V.speed_kmh) + ' km/h' : '',
        isNum(V.battery_pct) ? 'battery ' + Math.round(V.battery_pct) + '%' : '', isNum(V.mileage_km) ? V.mileage_km + ' km' : '',
        V.error || V.lock || ''].filter(Boolean);
      bus = (part.join(' · ') || 'no values yet') + (V.bus === 'replay' ? ' (replayed log)' : '');
    }
    setText($('#ms-bus'), bus);
    let net = NO;
    if (netFresh()) {
      const hp = Object.entries(NET.health || {}).filter(([k]) => k !== NET.provider)
        .map(([k, h]) => `${LINK_NAME[k] || k} ${h === true ? 'up' : h === false ? 'down' : '?'}`);
      net = `${LINK_NAME[NET.provider] || NET.provider}${NET.manual ? ', chosen by hand' : ', automatic'}${hp.length ? ' · ' + hp.join(' · ') : ''}${NET.dry_run ? ' (dry run)' : ''}`;
    } else if (cfg.host) net = `no answer from the gateway switcher (${qtb ? 'UDP 5005' : 'HTTP ' + SW_HTTP})`;
    setText($('#ms-net'), net);

    // mode switch: the layout chosen here; "pending" while the vehicle has not taken it yet
    $$('#mode button').forEach(b => {
      const on = b.dataset.v === cfg.mode;
      if (b.dataset.v === 'drone') { const up = !!DR() && DR().linkUp(); setClass(b, 'on', on && up); setClass(b, 'pending', on && !up); return; }
      const want = b.dataset.v === 'auto' ? 'AUTO' : 'MANUAL';
      setClass(b, 'on', on && driveFresh() && D.mode === want && t.host);
      setClass(b, 'pending', on && !(driveFresh() && D.mode === want && t.host));
    });

    // top-right telemetry: fixed widths, "-" without data
    const v = missionFresh() ? M.vehicle || {} : {};
    const acc = v.fix && isNum(v.hacc) ? v.hacc : null;
    setText($('#v-gps'), acc == null ? NO : acc.toFixed(1));
    $('#st-gps').className = 'stat ' + (!missionFresh() ? '' : !v.fix ? 'bad' : acc != null && acc < 3 ? 'ok' : 'warn');
    // speed: the UGV's own speedometer (RS485, whole km/h) first, then GNSS, then the odometry
    const vb = busOk() ? V : {};
    let spd = null, spdText = NO, spdFrom = '';
    if (isNum(vb.speed_kmh)) { spd = vb.speed_kmh / 3.6; spdText = String(Math.round(vb.speed_kmh)); spdFrom = "the UGV's dashboard (RS485)"; }
    else {
      if (isNum(v.speed)) { spd = v.speed; spdFrom = 'GNSS'; }
      else if (driveFresh() && D.odom && isNum(D.odom.v)) { spd = D.odom.v; spdFrom = 'odometry'; }
      if (spd != null) spdText = Math.abs(spd * 3.6).toFixed(1);
    }
    setText($('#v-speed'), spdText);
    $('#st-speed').title = spdFrom ? `Speed, from ${spdFrom}` : 'Speed';
    const vg = $('#v-vgear'), gr = vb.gear || '';
    setText(vg, gr);
    if (vg.dataset.g !== gr) vg.dataset.g = gr;
    const bat = isNum(vb.battery_pct) ? vb.battery_pct : null;
    setText($('#v-batt'), bat == null ? NO : String(Math.round(bat)));
    $('#st-batt').className = 'stat ' + (bat == null ? '' : bat <= 20 ? 'bad' : bat <= 35 ? 'warn' : 'ok');
    setText($('#v-link'), rb.open && isNum(rb.rtt) ? String(Math.round(rb.rtt)) : NO);
    $('#st-link').className = 'stat ' + (!rb.open ? 'bad' : isNum(rb.rtt) ? (rb.rtt < 300 ? 'ok' : 'warn') : '');
    setText($('#v-time'), new Date().toTimeString().slice(0, 5));

    // heading tape (DRONE: the drone's, drone.js)
    const hd = isNum(v.heading) ? ((v.heading % 360) + 360) % 360 : null;
    if (cfg.mode !== 'drone') {
      $('#tape-strip').style.transform = `translateX(${-(hd || 0) * PX_DEG}px)`;
      setText($('#tape-box'), hd == null ? NO : String(Math.round(hd) % 360).padStart(3, '0') + '° ' + CARD[Math.round(hd / 45) % 8]);
    }

    // bottom readouts
    const s = driveFresh() && t.host ? D.sent || {} : {};
    const p = missionFresh() ? M.progress || {} : {};
    if (cfg.mode === 'teleop') {
      // what goes to the UGV's sticks: this console's (sent), or the remote's own while it drives
      const src = driveFresh() && t.host ? s : remoteDrives() && t.remote ? t.remote : null;
      const g = src && src.gear ? src.gear : driveFresh() && t.gear && t.gear !== '-' ? t.gear : NO;
      const piv = g === 'N';
      tele(1, 'GEAR', g, '');
      tele(2, piv ? 'PIVOT SPEED' : 'THROTTLE', src && isNum(src.thr) ? String(Math.max(0, piv ? src.speed : src.thr)) : NO, '%');
      tele(3, piv ? 'ROTATE' : 'STEER', src && isNum(src.steer) ? String(piv ? src.rotate : src.steer) : NO, '%');
      // auto_rf_teensy.cpp: the sticks' limit in km/h (30), unless the remote's own build caps it lower (rear, safe: %)
      const kmhCap = driveFresh() && t.connected && isNum(t.vmax) && (t.host || !(t.lim < 100));
      tele(4, 'SPEED CAP', kmhCap ? String(t.vmax) : driveFresh() && t.connected && isNum(t.hlim) ? String(t.host ? t.hlim : t.lim) : NO,
        kmhCap ? 'km/h' : '%');
    } else if (cfg.mode === 'auto') {                       // DRONE: the drone's, drone.js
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
    // a subscriber watching the driver in TELEOPERATION: the sticks show what goes to the vehicle (D.sent), live
    const watchSrc = !isD() && cfg.mode === 'teleop' && driveFresh() && D.mode === 'MANUAL' && t.host && D.sent ? D.sent : null;
    live = cfg.mode === 'teleop' && (remoteDrives() || !!watchSrc);
    setClass(app, 'rc-live', live);
    // in autonomous they are there to take over: not dimmed while that is possible
    const canTake = cfg.mode === 'auto' && rb.open && !estop;
    $$('#stick-l, #stick-r, #gear').forEach(el => setClass(el, 'off', (!manualOk && !live && !canTake) || !isD()));
    setClass(app, 'ov-armed', canTake && !ov && ovRearm);
    // ... and the console's gear follows the vehicle's while AUTO drives, so the sticks take over in that gear
    if (cfg.mode === 'auto' && !ov && !live && !$$('.stick.active').length && GEARS.includes(t.gear) && t.gear !== gear) gear = t.gear;
    const rc = live ? (remoteDrives() ? t.remote : watchSrc) : null;
    if (live) {
      const n = !!rc && rc.gear === 'N';
      knobAt($('#stick-l'), n ? rc.rotate / 100 : 0, rc && !n ? rc.thr / 100 : 0);
      knobAt($('#stick-r'), rc && !n ? rc.steer / 100 : 0, n ? rc.speed / 100 : 0);
      $('#gear').dataset.g = rc ? rc.gear : '';
    } else {
      const i = inputs(), n = pivot();
      if (!$('#stick-l').classList.contains('active')) knobAt($('#stick-l'), n ? i.rot : 0, n ? 0 : i.up);
      if (!$('#stick-r').classList.contains('active')) knobAt($('#stick-r'), n ? 0 : i.steer, n ? i.up : 0);
      $('#gear').dataset.g = gear;
    }
    const g = $('#gear').dataset.g, n = g === 'N';
    setClass($('#stick-l'), 'thr', !n); setClass($('#stick-l'), 'rot', n);
    setClass($('#stick-r'), 'thr', n); setClass($('#stick-r'), 'rot', !n);
    setText($('#sl-name'), n ? 'PIVOT' : 'THROTTLE');
    setText($('#sl-t'), n ? '' : g === 'R' ? 'BACK' : 'FWD');
    setText($('#sl-l'), n ? '⟲' : ''); setText($('#sl-r'), n ? '⟳' : '');
    setText($('#sr-name'), n ? 'PIVOT SPEED' : 'STEER');
    setText($('#sr-t'), n ? 'FAST' : '');
    setText($('#sr-l'), n ? '' : 'L'); setText($('#sr-r'), n ? '' : 'R');

    // the link: lit = what the vehicle is driven over now; the dot = its internet link
    const up = uplink(), rd = remoteDrives();
    $$('#net button').forEach(b => {
      setClass(b, 'on', !rd && b.dataset.v === up);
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
    setClass($('#act-rc'), 'lit', rd);                      // the remote drives (2.4 GHz)

    // the mission panel
    const ps = $('#p-state');
    setClass($('#plan'), 'running', ['RUNNING', 'PAUSED', 'STARTING'].includes(st));   // the readouts, not the summary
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
    if (driveFresh() && t.connected && !t.rx) warns.push(['bad', remoteWhy(t)]);
    if (driveFresh() && t.st === 'GEARCUT') warns.push(['', 'Gear changed with the throttle up: throttle back to stop']);
    if (live && !t.remote && t.rx) warns.push(['', 'The drive Teensy does not report the remote\'s sticks (older firmware)']);
    if (missionFresh() && !v.fix) warns.push(['', 'No GNSS fix']);
    if (cfg.mode === 'auto' && missionFresh() && !cal && !hcalOk()) warns.push(['act-hcal', hcalStatus().state === 'checking' ? 'Heading: checking the calibration'
      : 'Heading not calibrated: Calibrate before Start']);           // tap it: the calibration
    if (cfg.mode === 'auto' && driveFresh() && D.auto_ready === false)
      warns.push(['', T().fw === 'auto' ? 'AUTO: no speed reading (dashboard or GNSS)' : 'AUTO not calibrated']);
    if (!isD() && cfg.mode !== 'drone') { const d = driverNow(); warns.push(['role-chip', d && !d.mine ? `S · watching: ${d.name} drives` : 'S · watching: nobody drives (D to drive)']); }
    if (busOk() && V.error) warns.push(['bad', `UGV dashboard: ${V.error}`]);
    else if (busOk() && V.lock === 'LOCK') warns.push(['bad', 'UGV dashboard: LOCK']);
    if (busOk() && isNum(V.battery_pct) && V.battery_pct <= 20) warns.push(['bad', `Battery ${Math.round(V.battery_pct)}%`]);
    if (busFresh() && !busOk()) warns.push(['', `No UGV dashboard data: RS485 ${V.bus}`]);
    if (netFresh() && NET.health && NET.health[NET.provider] === false) warns.push(['', `No internet through ${LINK_NAME[NET.provider] || NET.provider}`]);
    if (rb.open && !rtc && vTier >= 2 && main === 'video')
      warns.push(['', `Slow link (${Math.round(rb.rtt)} ms): camera ${(1000 / vidMs()).toFixed(vidMs() > 1000 ? 1 : 0)} fps, the controls first`]);
    if (ptzName() && rb.open) {
      if (ptzBad()) warns.push(['bad', ptzWhy()]);
      else if (!ptzFresh() && now() - ptzSince > 4000) warns.push(['', 'No zoom control: restart ipcams.sh on the vehicle']);
    }
    const wk = warns.map(x => x.join(':')).join('|');
    if (cfg.mode !== 'drone' && wk !== render.wk) {             // DRONE: the drone's (drone.js)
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
        else if (follow && !cal && cfg.mode !== 'drone' && !(cfg.mode === 'auto' && main === 'map' && plan.length)) map.panTo(ll, { animate: false });
      } else if (map.hasLayer(vehMk)) vehMk.remove();
      trailTick(v);
      hcalTick(v);
      const sg = missionFresh() && M.subgoal;
      if (sg) { subMk.setLatLng(sg); if (!map.hasLayer(subMk)) subMk.addTo(map); } else if (map.hasLayer(subMk)) subMk.remove();
      updatePlanLine();
      if (G && G.route && G.route.length && st === 'READY' && !fitted) { fitted = true; fitRoute(); }
    }
    if (ptzName()) ptzShow();
    // the override banner
    setClass(app, 'overriding', !!ov);
    if (ov) {
      const el = Math.max(0, Math.floor((now() - ov.t0) / 1000));
      setText($('#ov-time'), `${Math.floor(el / 60)}:${String(el % 60).padStart(2, '0')}`);
      const back = ovBack();
      setText($('#ov-resume-t'), back ? 'Resume AUTO' : 'Done · hold');
      const pr = missionFresh() ? M.progress || {} : {};
      setText($('#ov-text'), !rb.open ? 'Link lost: it stops by itself'
        : back === 'mission' ? `Mission paused${pr.wp_total ? ` · waypoint ${pr.wp_next}/${pr.wp_total}` : ''}`
        : back === 'auto' ? 'AUTO waits for you' : 'No mission to go back to');
    }
    // the small camera windows: how many, their picture, or why there is none
    for (let k = 1; k <= 3; k++) setClass(app, 'camwin-' + k, cfg.camwin === k);
    setClass(app, 'no-rear', cfg.camwin < 2);
    for (const x of extras) {
      const xl = now() - x.last < Math.max(2500, 2.5 * (x.ms || 500));
      x.none.style.display = xl ? 'none' : '';
      setText(x.whyEl, !rb.open ? 'NO LINK' : x.how === 'paused' ? 'SLOW LINK · PAUSED' : 'NO SIGNAL');
    }
    // the camera: "No video" when frames stop
    const videoLive = now() - lastFrame < Math.max(2000, 2.5 * vidMs());
    $('#novideo').style.display = videoLive ? 'none' : '';
    const camName = (CAM_NAME[cfg.cam] || 'Camera').toUpperCase();
    setText($('#nv-text'), rb.open ? `${camName} · NO SIGNAL` : 'NO VIDEO');
    setText($('#nv-sub'), !rb.open ? (cfg.host ? `no link to ${cfg.host}` : 'not connected')
      : rtc ? `H.264 over WebRTC from ${cfg.host}:${RTC_PORT} (video_relay.sh on the vehicle; opening it takes a second or two)`
      : IPCAM[cfg.cam] ? `${camTopic} · ipcams.launch.py on the vehicle (opening it takes a few seconds)` : camTopic);
    setClass($('#videowrap'), 'h264', !!rtc && videoLive);
    if (DR()) DR().render();                                    // the drones: on the map always; DRONE: all of it
  }
  /** A bottom readout (and the mission panel's copy). */
  function tele(n, label, val, unit) {
    setText($(`#t${n}-l`), label); setText($(`#t${n}`), val); setText($(`#t${n}-u`), val === NO ? '' : unit);
    setText($(`#pn${n}-l`), label); setText($(`#pn${n}`), val === NO || !unit ? val : `${val} ${unit}`);
  }

  // ---------------- start ----------------
  let qtb = null;
  function start(c) {
    if (c) {
      if (c.host) cfg.host = c.host;
      if (c.port) cfg.port = c.port;
      if (c.camera_topic) { cfg.topic = c.camera_topic; $('#set-topic').value = cfg.topic; }
      if (c.mode === 'teleop' || c.mode === 'auto' || c.mode === 'drone') cfg.mode = c.mode;
    }
    initMap();
    if (window.DRONE && window.DRONE.init) {
      try {
        window.DRONE.init({ app, cfg, store, $, $$, icon, setText, setClass, isNum, fmtDist, haversine, now, toast, log, onPress,
          confirmAction, closeConfirm, closeSettings, map: () => map, main: () => main, setMain, layout, toggleLayer,
          setCamera, tele, PX_DEG, CARD, whepOpen, whepWhy, H264, RTC_PORT, camName: c2 => CAM_NAME[c2] || 'Camera',
          ugv: () => { const v = missionFresh() && M.vehicle; return v && v.fix ? { lat: v.lat, lon: v.lon, heading: v.heading } : null; },
          isD, canDrive,
          onSettings: f => hooks.settings.push(f), onHost: f => hooks.host.push(f) });
      } catch (e) { console.error('drone: ' + (e && e.stack || e)); }
    }
    setClass(app, 'plan-hidden', cfg.panel === 'hidden');
    setMode(cfg.mode, false);
    if (!CAMS.includes(cfg.cam) && cfg.cam !== 'risk') cfg.cam = 'front';   // the old 'driver' and 'cctv': this CCTV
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
    if (p.gone || cfg.mode === 'drone' || !isD()) { pad = null; return; }   // DRONE: a gamepad does not drive the UGV; S: nothing
    pad = { steer: clamp1(p.steer), thr: clamp1(p.thr), rotate: clamp1(p.rotate) };
    // A transmitter's gear switch: in autonomous only when it moves (it is not where the vehicle's gear is)
    if (GEARS.includes(p.gear)) { const moved = p.gear !== padGear; padGear = p.gear; if (cfg.mode === 'teleop' || moved) setGear(p.gear, 'gamepad'); }
    if (p.shift) setGear(GEARS[Math.max(0, Math.min(2, GEARS.indexOf(gear) + (p.shift === 'up' ? -1 : 1)))], 'gamepad');
    if (cfg.mode === 'auto') maybeTakeOver('gamepad');
  };
  if (window.qt && window.qt.webChannelTransport && window.QWebChannel) {
    new QWebChannel(window.qt.webChannelTransport, ch => {
      qtb = ch.objects.gcs;
      qtb.pad.connect(js => window.gcsPad(js));
      if (qtb.net) qtb.net.connect(js => window.gcsNet(js));
      qtb.config(js => { let c = {}; try { c = JSON.parse(js); } catch (e) { /* defaults */ } start(c); });
    });
  } else start(null);
})();
