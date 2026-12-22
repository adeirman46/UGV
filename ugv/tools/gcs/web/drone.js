/* Pindad UGV ground control: DRONE mode, the Pindad UGV - UAV cockpit (Reverse-Engineer-Drone-SJRC-F22S2) inside it.
 * The drones fly from the DGX: its drone link (scripts/run/module/drone_link.sh: the drone ground station without a
 * window, pindad_gcs --serve) talks to each drone's remote through that drone's USB bridge (ESP32-P4: drone 1 at
 * 192.168.50.2, drone 2 at .4) and serves this console on ws://<DGX>:9092/ws, over Tailscale like rosbridge:
 *   in   {"t": "state"}: each drone (link, telemetry "d", home, mission, limits, alerts) and the swarm, 5 a second
 *        (1 a second while another mode is shown: the drones on the map only)
 *   out  sticks (the drone picked, at least every 0.1 s while held: the drone hovers 0.4 s after the last),
 *        command (take off, land, home, stop, photo, record, gimbal, ...), mission, limits, swarm, set
 * Here: the sticks fly the drone picked (D1 / D2), the left buttons take off or land, return home, stop; its camera
 * (H.264 over WebRTC from MediaMTX where that plays, else small JPEGs from the drone link), photo, video, gimbal;
 * PLAN: its waypoint mission; SWARM: both drones together. The UGV is not driven in this mode (DRONE asks it to
 * HOLD if this console was driving it; AUTO keeps its mission), its cameras and the map stay: the second small
 * window shows the UGV's camera (tap: it goes big, the drone small). The drones and the UGV are on the map in every
 * mode, named D1, D2, UGV. */
'use strict';
(function () {
  const DRONE = window.DRONE = {};
  let G = null;                                  // the console (app.js): helpers, map, camera
  let $, $$, setText, setClass, icon, toast, now, store, isNum, fmtDist, haversine;

  const FLY_MODES = { 1: 'Returning home', 2: 'Follow me', 3: 'Orbit', 4: 'Waypoint mission', 9: 'Cruise', 11: 'Comet' };
  const COLORS = ['#4da3ff', '#ff7eb6'];      // drone 1 blue, drone 2 pink (the UGV is green)
  const DPORT = 9092;
  let S = null, St = -1e9;                       // the newest state from the drone link
  let A = 0;                                     // the drone the cockpit shows and flies (0, 1)
  let dview = 'fly';                             // fly | plan | swarm
  let big = true;                                // its camera is the big picture (else the UGV's, the drone small)
  let mainBefore = 'video';                      // the big picture before PLAN / SWARM took the map
  const dcfg = {};
  const fresh = () => link.open && S && now() - St < 3000;
  const dr = i => (fresh() && S.drones && S.drones[i === undefined ? A : i]) || null;
  const inMode = () => G && G.cfg.mode === 'drone';
  const f1 = v => !isNum(v) ? '-' : (Math.abs(v) < 0.05 ? '0.0' : v.toFixed(1));
  const f0 = v => !isNum(v) ? '-' : String(Math.round(v));
  const mmss = s => { s = Math.max(0, Math.floor(s || 0)); return `${String(Math.floor(s / 60)).padStart(2, '0')}:${String(s % 60).padStart(2, '0')}`; };
  const esc = t => String(t).replace(/[&<>"]/g, c => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' }[c]));
  const hostOf = () => dcfg.host || G.cfg.host;
  const hb = h => h.includes(':') && !h.startsWith('[') ? `[${h}]` : h;

  // ---------------- the drone link (ws://<DGX>:9092/ws) ----------------
  const link = { ws: null, url: '', open: false, want: false, rtt: NaN, n: 0, calls: new Map(), hello: null, rate: 0,
    pingAt: 0, pingWait: false, since: 0, said: '' };
  function connect() {
    const h = hostOf();
    const url = h ? `ws://${hb(h)}:${dcfg.port}/ws` : '';
    setText($('#dset-url'), url || 'no address (Settings › Vehicle)');
    if (url === link.url && link.ws) return;
    if (link.ws) { try { link.ws.onclose = null; link.ws.close(); } catch (e) { /* closing */ } }
    link.ws = null; link.open = false; link.url = url; link.rate = 0;
    if (url) open();
  }
  function open() {
    let ws;
    try { ws = new WebSocket(link.url); } catch (e) { setTimeout(() => { if (!link.ws) open(); }, 3000); return; }
    link.ws = ws;
    ws.onopen = () => {
      link.open = true; link.since = now(); link.rate = 0; link.pingWait = false;
      watchRate();
      G.log(`Drone link: connected (${link.url})`);
      if (inMode()) toast('Drone link connected.', 'ok');
    };
    ws.onclose = () => {
      const was = link.open;
      link.open = false; link.rtt = NaN; link.hello = null;
      for (const [, cb] of link.calls) cb({ error: 'The drone link closed.' });
      link.calls.clear();
      if (was) { G.log('Drone link: lost, reconnecting'); if (inMode()) toast('Drone link lost: reconnecting… The drones hover without sticks.', 'bad'); }
      releaseSticks(false);
      if (link.ws === ws) setTimeout(() => { if (link.ws === ws) open(); }, 3000);
    };
    ws.onmessage = e => {
      let m;
      try { m = JSON.parse(e.data); } catch (x) { return; }
      if (m.t === 'state') { S = m; St = now(); onState(); }
      else if (m.t === 'reply') { const cb = link.calls.get(m.id); if (cb) { link.calls.delete(m.id); cb(m); } }
      else if (m.t === 'pong') { if (m.id === link.pingAt) { link.rtt = now() - link.pingAt; link.pingWait = false; } }
      else if (m.t === 'hello') link.hello = m;
    };
  }
  // D / S (app.js, 2026-12-17): only the driver flies; a subscriber watches (the video, the readouts, the map)
  const CONTROL = new Set(['sticks', 'command', 'mission', 'swarm', 'clearMission', 'set', 'limits']);
  const subscriber = () => !!(G && G.isD && !G.isD());
  function send(o) {
    if (CONTROL.has(o.op) && subscriber()) return false;
    if (!link.open || !link.ws || link.ws.readyState !== 1) return false;
    link.ws.send(JSON.stringify(o));
    return true;
  }
  /** A request with an answer: cb({error, data}). */
  function request(o, cb) {
    if (CONTROL.has(o.op) && subscriber()) { if (cb) cb({ error: 'Subscriber (S): only the driver (D) controls the drones. D at the top left.' }); return; }
    const id = ++link.n;
    if (cb) link.calls.set(id, cb);
    if (!send(Object.assign({ id }, o))) {
      link.calls.delete(id);
      if (cb) cb({ error: 'No drone link: is drone_link.sh running on the DGX?' });
      return;
    }
    if (cb) setTimeout(() => { const c = link.calls.get(id); if (c) { link.calls.delete(id); c({ error: 'The drone link did not answer.' }); } }, 6000);
  }
  // the round trip, every second (an unanswered one counts as at least that slow)
  setInterval(() => {
    if (!link.open) return;
    const t = now();
    if (link.pingWait && t - link.pingAt < 6000) { link.rtt = Math.max(isNum(link.rtt) ? link.rtt : 0, t - link.pingAt); return; }
    link.pingWait = true; link.pingAt = t;
    send({ op: 'ping', id: t });
  }, 1000);
  /** States a second: 5 while flying here, 1 otherwise (the drones on the map only). */
  function watchRate() {
    const r = inMode() ? 5 : 1;
    if (link.open && r !== link.rate && send({ op: 'watch', rate: r })) link.rate = r;
  }

  // ---------------- commands ----------------
  /** A drone command; the reason as a toast if refused, okMsg if accepted. */
  function run(name, okMsg, i) {
    const d = i === undefined ? A : i;
    request({ op: 'command', drone: d, name }, r => {
      if (r.error) toast(r.error, 'bad'); else if (okMsg) toast(okMsg, 'ok');
    });
  }
  function ready(needDrone) {
    if (subscriber()) { G.canDrive(); return false; }       // before any question: a subscriber does not fly
    if (!link.open) { toast(`No drone link: start it on the DGX (scripts/run/module/drone_link.sh), then it connects here by itself.`, 'bad'); return false; }
    const d = dr();
    if (!d) { toast('Waiting for the drones\' state…', 'bad'); return false; }
    if (!d.link.connected) { toast(`${d.name}: ${noLinkWhy(d)}`, 'bad'); return false; }
    if (needDrone && !d.d.fresh) { toast(`${d.name}: no live data from the drone. Is it switched on?`, 'bad'); return false; }
    return true;
  }
  const bridgeIp = d => (d.spec.match(/\/\/([^:/]+)/) || [])[1] || d.spec;
  /** Why a drone has no link, and what to do: the bridge is not on the network, or it has no remote on its USB. */
  function noLinkWhy(d) {
    return d.link.bridge
      ? `its bridge (${bridgeIp(d)}) answers, but no remote on its USB. Switch the remote on; its cable in the bridge's ` +
        'bottom-left USB-A socket (through the OTG adapter, jumper H3 off). Then it connects by itself.'
      : `its bridge (${bridgeIp(d)}) does not answer: is it powered, its Ethernet cable in the DGX's switch?`;
  }
  const blockerText = () => { const b = (dr() || {}).blockers || []; return b.length ? 'The drone may refuse to start: ' + b.join(' ') : ''; };
  function actFly() {
    if (!ready(true)) return;
    const d = dr().d, n = dr().name;
    if (d.armed === 2) {
      G.confirmAction({ title: `Land ${n}?`, icon: 'i-land', kind: 'warn', label: 'Slide to land',
        text: 'The drone descends and lands where it is. Make sure the area below it is clear.', action: () => run('land', `${n}: landing`) });
    } else {
      G.confirmAction({ title: `Take off ${n}?`, icon: 'i-takeoff', kind: 'ok', label: 'Slide to take off',
        text: (d.armed === 0 ? 'Starts the motors, then takes off, ' : 'Takes off, ') + 'climbs a little and hovers. ' +
          (d.indoor === 1 ? 'Attitude mode: it does not hold position against wind.' : 'GPS mode: it holds its position.'),
        warn: d.armed === 0 ? blockerText() : '', action: () => run('takeoff', `${n}: take off sent`) });
    }
  }
  function rthReason(d) {
    if (d.armed !== 2) return 'Return to home works in flight only.';
    if (d.indoor === 1) return 'Return to home needs GPS mode: hold the GPS button on the remote for 3 s.';
    if (!d.gpsFine) return 'Return to home needs a GPS fix.';
    return '';
  }
  function actRth() {
    if (!ready(true)) return;
    const d = dr().d, n = dr().name, why = rthReason(d);
    if (why) { toast(why, 'bad'); return; }
    G.confirmAction({ title: `${n}: return to home?`, icon: 'i-home', kind: 'warn', label: 'Slide to return home',
      text: `Climbs to the return height, flies back to the take-off point (${fmtDist(d.dist || 0)} away) and lands.`,
      action: () => run('rth', `${n}: returning home`) });
  }
  function actStop() { if (ready(false)) run('cancel', `${dr().name}: automatic flight stopped, it hovers.`); }
  function actMotors() {
    if (!ready(true)) return;
    const d = dr().d;
    if (d.armed !== 0) { toast('The motors are already running. To stop them on the ground, hold the remote\'s left stick down for 2 s.'); return; }
    G.confirmAction({ title: `Start ${dr().name}'s motors?`, icon: 'i-prop', kind: 'warn', label: 'Slide to start motors',
      text: 'The propellers spin. Keep people and hands clear. The drone stays on the ground until you climb or take off.',
      warn: blockerText(), action: () => run('unlock', 'Start motors sent') });
  }

  // ---------------- the sticks (Mode 2: left climb / turn, right forward / sideways) ----------------
  const st = { l: [0, 0], r: [0, 0], active: 0 };
  let lastSend = 0, keep = null, stickDrone = -1;
  function shape(v) { const a = Math.min(1, Math.abs(v)), e = 0.35; return Math.sign(v) * (e * a * a * a + (1 - e) * a) * dcfg.sens; }
  function axes() {  // yaw, throttle, roll, pitch
    const L = st.l, R = st.r;
    return dcfg.mode === 1 ? [L[0], R[1], R[0], L[1]] : [L[0], L[1], R[0], R[1]];
  }
  const canFly = () => inMode() && dview === 'fly' && link.open && !subscriber();
  function sendSticks(force) {
    if (!canFly()) return;
    const t = now();
    if (!force && t - lastSend < 50) return;
    lastSend = t;
    stickDrone = A;
    send({ op: 'sticks', drone: A, v: axes().map(shape).map(x => +x.toFixed(3)) });
  }
  function makeStick(el, key) {
    const k = $('.knob', el);
    let id = null, cx = 0, cy = 0, r = 1;
    function move(e) {
      let dx = e.clientX - cx, dy = e.clientY - cy;
      const d = Math.hypot(dx, dy);
      if (d > r) { dx *= r / d; dy *= r / d; }
      k.style.transform = `translate(${dx}px, ${dy}px)`;
      st[key] = [dx / r, -dy / r];
      sendSticks(false);
    }
    el.addEventListener('pointerdown', e => {
      if (id !== null) return;
      if (subscriber()) { G.canDrive(); return; }
      if (!link.open) toast('No drone link: the sticks do nothing.', 'bad');
      else if (!(dr() && dr().d.fresh)) toast(`${(dr() || { name: 'The drone' }).name}: no live data, the sticks do nothing.`, 'bad');
      id = e.pointerId;
      el.setPointerCapture(id);
      const b = el.getBoundingClientRect();
      cx = b.left + b.width / 2; cy = b.top + b.height / 2; r = b.width / 2 - k.offsetWidth / 2;
      el.classList.add('active');
      st.active++;
      if (st.active === 1) keep = setInterval(() => sendSticks(true), 100);
      move(e);
    });
    el.addEventListener('pointermove', e => { if (e.pointerId === id) move(e); });
    const end = e => {
      if (e.pointerId !== id) return;
      id = null;
      el.classList.remove('active');
      k.style.transform = '';
      st[key] = [0, 0];
      st.active = Math.max(0, st.active - 1);
      sendSticks(true);
      if (!st.active) { clearInterval(keep); keep = null; setTimeout(() => sendSticks(true), 60); }
    };
    el.addEventListener('pointerup', end);
    el.addEventListener('pointercancel', end);
    el.addEventListener('lostpointercapture', end);
  }
  /** Both sticks back to the middle; `tell`: the drone that had them gets the centre at once. */
  function releaseSticks(tell) {
    st.l = [0, 0]; st.r = [0, 0];
    $$('.dstick .knob').forEach(k => { k.style.transform = ''; });
    if (tell && stickDrone >= 0 && link.open) send({ op: 'sticks', drone: stickDrone, v: [0, 0, 0, 0] });
  }
  function labelSticks() {
    const set = (p, name, t, b, l, r) => { setText($(`#${p}-name`), name); setText($(`#${p}-t`), t); setText($(`#${p}-b`), b); setText($(`#${p}-l`), l); setText($(`#${p}-r`), r); };
    if (dcfg.mode === 1) { set('dsl', 'PITCH · YAW', 'FWD', 'BACK', '⟲', '⟳'); set('dsr', 'THROTTLE · ROLL', 'UP', 'DOWN', 'L', 'R'); }
    else { set('dsl', 'THROTTLE · YAW', 'UP', 'DOWN', '⟲', '⟳'); set('dsr', 'PITCH · ROLL', 'FWD', 'BACK', 'L', 'R'); }
  }

  // ---------------- the camera: photo, video, gimbal ----------------
  function holdButton(el, name, every) {
    let timer = null;
    const stop = () => { if (timer) { clearInterval(timer); timer = null; } el.classList.remove('held'); };
    el.dataset.press = '';
    el.addEventListener('pointerdown', e => {
      if (e.button > 0) return;
      e.preventDefault();
      if (!ready(false)) return;
      try { el.setPointerCapture(e.pointerId); } catch (x) { /* the release still comes */ }
      el.classList.add('held');
      run(name);
      timer = setInterval(() => run(name), every);
    });
    for (const ev of ['pointerup', 'pointercancel', 'lostpointercapture']) el.addEventListener(ev, stop);
  }

  // ---------------- the drone's picture: WebRTC (MediaMTX, H.264) or small JPEGs ----------------
  // drone N's camera is H.265; the drone link encodes it again as H.264 on the GPU for MediaMTX
  // (http://<DGX>:8889/droneN/whep), only while somebody watches. Where H.264 does not play (the desktop's Qt window),
  // on a slow link, or if WebRTC fails: JPEGs from the drone link itself, one at a time (the next asked for when one
  // has arrived: never a queue in front of the sticks), up to 10 a second.
  const dv = { drone: -1, how: '', hold: null, backoff: 0, last: -1e9, token: 0, seq: -1, url: '', why: '', since: 0, activeAt: -1e9 };
  const dvEls = () => big ? { v: $('#dvrtc'), i: $('#dvimg') } : { v: $('#d2rtc'), i: $('#d2img') };
  function dvWanted() {
    const d = dr();
    if (d && d.video && d.video.active) dv.activeAt = now();     // a short gap in the drone's video does not close it
    // shown big, or (Settings › Camera windows 2 or more) in the second small window: else no stream at all
    return inMode() && dview === 'fly' && (big || G.cfg.camwin >= 2) && d && d.link.connected && d.link.videoOn
      && now() - dv.activeAt < 10000 ? A : -1;
  }
  function dvClose() {
    const h = dv.hold;
    dv.hold = null; dv.token++;
    if (h) {
      try { if (h.pc) h.pc.close(); } catch (e) { /* closed */ }
      if (h.session) fetch(h.session, { method: 'DELETE' }).catch(() => { /* gone already */ });
    }
    for (const v of [$('#dvrtc'), $('#d2rtc')]) { v.srcObject = null; v.classList.remove('on'); }
    for (const i of [$('#dvimg'), $('#d2img')]) i.removeAttribute('src');
    if (dv.url) { URL.revokeObjectURL(dv.url); dv.url = ''; }
    dv.last = -1e9;
  }
  function dvFail(why) {
    if (!dv.hold) return;
    G.log(`Drone video: H.264 (WebRTC) ${why}: JPEG from the drone link for now`);
    dv.why = why;
    dvClose();
    dv.backoff = now() + 30000;
    dv.how = '';
    dvApply();
  }
  function dvApply() {
    const want = dvWanted();
    const good = isNum(link.rtt) ? link.rtt < 600 : true;
    const how = want < 0 ? '' : G.H264 && G.cfg.rtc && good && now() > dv.backoff ? 'rtc' : 'jpeg';
    if (want === dv.drone && how === dv.how) { dvPlace(); return; }
    dvClose();
    dv.drone = want; dv.how = how; dv.since = now();
    if (how === 'rtc') {
      const el = dvEls().v;
      const hold = { pc: null, session: '', t0: now(), el, live: () => dv.hold === hold, fail: dvFail };
      dv.hold = hold;
      G.whepOpen(`http://${hb(hostOf())}:${G.RTC_PORT}/drone${want + 1}/whep`, hold).catch(e => { if (dv.hold === hold) dvFail(G.whepWhy(e)); });
    } else if (how === 'jpeg') jpegLoop(dv.token, want);
  }
  /** The picture goes where it is shown now: big (the camera) or the second small window. */
  function dvPlace() {
    const h = dv.hold, els = dvEls();
    if (h && h.el !== els.v) {
      const s = h.el.srcObject;
      h.el.srcObject = null; h.el.classList.remove('on');
      h.el = els.v;
      if (s) { h.el.srcObject = s; h.el.play().catch(() => { /* muted: plays */ }); }
    }
    if (dv.how === 'jpeg') {
      const other = big ? $('#d2img') : $('#dvimg');
      if (other.getAttribute('src')) { els.i.src = other.getAttribute('src'); other.removeAttribute('src'); }
    }
  }
  async function jpegLoop(token, n) {
    while (dv.token === token) {
      const t0 = now();
      try {
        const ctl = new AbortController(), to = setTimeout(() => ctl.abort(), 6000);
        const r = await fetch(`http://${hb(hostOf())}:${dcfg.port}/video/${n + 1}.jpg?after=${dv.seq}`, { cache: 'no-store', signal: ctl.signal });
        clearTimeout(to);
        if (dv.token !== token) return;
        dv.seq = +(r.headers.get('X-Seq') || dv.seq);
        if (r.status === 200) {
          const b = await r.blob();
          if (dv.token !== token) return;
          const u = URL.createObjectURL(b), old = dv.url;
          dv.url = u;
          dvEls().i.src = u;
          if (old) setTimeout(() => URL.revokeObjectURL(old), 1000);
          dv.last = now();
        }
      } catch (e) {
        if (dv.token !== token) return;
        dv.why = e && e.name === 'AbortError' ? 'no answer' : String(e && e.message || e);
        await new Promise(res => setTimeout(res, 1500));
      }
      // the sticks first: slower on a slow link, and while a stick is held
      const r = isNum(link.rtt) ? link.rtt : 300;
      const gap = (r < 250 ? 100 : r < 600 ? 250 : r < 1200 ? 600 : 1500) * (st.active ? 2 : 1);
      const wait = gap - (now() - t0);
      if (wait > 0) await new Promise(res => setTimeout(res, wait));
    }
  }
  function onVideoFrame(v) {
    if ('requestVideoFrameCallback' in HTMLVideoElement.prototype) {
      const f = () => { if (dv.hold && dv.hold.el === v) { dv.last = now(); v.classList.add('on'); } v.requestVideoFrameCallback(f); };
      v.requestVideoFrameCallback(f);
    } else {
      let vt = -1;
      setInterval(() => { if (dv.hold && dv.hold.el === v && v.currentTime !== vt) { vt = v.currentTime; dv.last = now(); v.classList.add('on'); } }, 200);
    }
  }
  function videoWatch() {
    if (dv.hold && now() - dv.hold.t0 > 9000 && now() - dv.last > 4000) dvFail('no picture');
    else if (dv.hold && isNum(link.rtt) && link.rtt > 1200) {   // the link got bad: JPEGs, which slow down with it
      G.log('Drone video: slow link: JPEG');
      dvClose(); dv.backoff = now() + 20000; dv.how = '';
    }
    dvApply();
  }
  /** Big picture: the drone (true) or the UGV's camera (false, the drone in the second small window). */
  function setBig(v) {
    if (v === big) return;
    big = v;
    store.set('drone.big', big);
    setClass(G.app, 'drone-big', big && inMode());
    G.setCamera(G.cfg.cam);         // the UGV's camera: big now, or into the small window
    dvPlace();
    render();
  }

  // ---------------- the map: both drones (D1, D2), the home of the one flown, its trail, its plan ----------------
  let map = null, mk = [], homeMk, homeLine, distMk, trail, planLine, targetMk, searchPin, trailPts = [], follow = true;
  function initMap() {
    map = G.map();
    const L = window.L;
    mk = COLORS.map((c, i) => L.marker([0, 0], { interactive: false, zIndexOffset: 1100 + i,
      icon: L.divIcon({ className: '', iconSize: [34, 34], iconAnchor: [17, 17],
        html: `<div class="mk-fleet" style="--c:${c}"><svg viewBox="0 0 40 40"><use href="#${i ? 'i-arrow3' : 'i-arrow2'}"/></svg><b>D${i + 1}</b></div>` }) }));
    homeMk = L.marker([0, 0], { interactive: false, icon: L.divIcon({ className: '', html: '<div class="mk-home dhome">H</div>', iconSize: [22, 22], iconAnchor: [11, 11] }) });
    homeLine = L.polyline([], { color: '#ffb547', weight: 2, opacity: 0.9, dashArray: '4 6' });
    distMk = L.marker([0, 0], { interactive: false, icon: L.divIcon({ className: 'dist-label', html: '', iconSize: null }) });
    trail = L.polyline([], { color: '#4dfcc0', weight: 2.5, opacity: 0.8 });
    planLine = L.polyline([], { color: '#ffffff', weight: 2.5, opacity: 0.9, dashArray: '7 7' });
    targetMk = L.marker([0, 0], { interactive: false, icon: L.divIcon({ className: '', html: '<div class="mk-target"></div>', iconSize: [30, 30], iconAnchor: [15, 15] }) });
    map.on('click', onMapClick);
    map.on('dragstart', () => { if (inMode()) { follow = false; setClass($('#mt-follow'), 'active', false); hideMenu(); } });
  }
  const showL = (l, on) => { if (!map) return; if (on && !map.hasLayer(l)) l.addTo(map); else if (!on && map.hasLayer(l)) l.remove(); };
  function renderMap() {
    if (!map) return;
    const live = fresh(), mode = inMode();
    (live ? S.drones : []).forEach((x, i) => {
      const m = mk[i], on = !!(x.d.hasFix && x.d.fresh);
      if (!m) return;
      showL(m, on);
      if (!on) return;
      m.setLatLng([x.d.lat, x.d.lon]);
      const el = m.getElement(), box = el && el.firstChild, svg = el && el.querySelector('svg');
      if (svg) svg.style.transform = `rotate(${x.d.yaw || 0}deg)`;
      if (box) setClass(box, 'active', mode && i === A);
    });
    if (!live) mk.forEach(m => showL(m, false));
    for (let i = live ? S.drones.length : 0; i < mk.length; i++) showL(mk[i], false);
    const x = dr(), d = x && x.d;
    const shown = mode && x;
    // home, the way home, the trail: the drone flown, in this mode
    if (shown && x.home) {
      showL(homeMk, true); homeMk.setLatLng([x.home.lat, x.home.lon]);
      const far = d.hasFix && (G.main() === 'map' || dview === 'plan');
      if (far) {
        homeLine.setLatLngs([[x.home.lat, x.home.lon], [d.lat, d.lon]]); showL(homeLine, true);
        distMk.setLatLng([(x.home.lat + d.lat) / 2, (x.home.lon + d.lon) / 2]); showL(distMk, true);
        const el = distMk.getElement();
        if (el) el.textContent = fmtDist(haversine([x.home.lat, x.home.lon], [d.lat, d.lon]));
      } else { showL(homeLine, false); showL(distMk, false); }
    } else { showL(homeMk, false); showL(homeLine, false); showL(distMk, false); }
    if (shown && d.hasFix && d.fresh) {
      const ll = [d.lat, d.lon], last = trailPts[trailPts.length - 1];
      if (!last || haversine(last, ll) > 1.5) { trailPts.push(ll); if (trailPts.length > 800) trailPts.shift(); trail.setLatLngs(trailPts); }
      if (follow && dview === 'fly') map.panTo(ll, { animate: false });     // big map, or the small window's
    }
    showL(trail, !!shown);
    if (dview === 'swarm' && mode && sw.follow) swFit(false);
    updatePlanLine();
  }
  function centerOnDrone(z) {
    const d = dr() && dr().d;
    if (d && d.hasFix) map.setView([d.lat, d.lon], z ? Math.max(map.getZoom(), z) : map.getZoom(), { animate: false });
    else toast('No drone position yet.');
  }

  // tap on the big map (fly view): Fly here
  let menuLL = null;
  function onMapClick(e) {
    if (!inMode()) return;
    if (dview === 'swarm') return;
    if (dview === 'plan') { addWaypoint(e.latlng); return; }
    if (G.main() !== 'map') return;
    menuLL = e.latlng;
    const p = map.latLngToContainerPoint(e.latlng), m = $('#mapmenu');
    m.style.left = Math.max(90, Math.min(innerWidth - 90, p.x)) + 'px';
    m.style.top = p.y + 'px';
    setClass(m, 'below', p.y < 150);
    const d = dr() && dr().d.hasFix ? haversine([dr().d.lat, dr().d.lon], [e.latlng.lat, e.latlng.lng]) : null;
    setText($('#mm-title'), d == null ? 'THIS POINT' : `${fmtDist(d)} FROM ${dr().name.toUpperCase()}`);
    m.classList.add('show');
    targetMk.setLatLng(e.latlng).addTo(map);
  }
  const flyHereActive = () => { const x = dr(); return x && x.mission && x.mission.total === 1 && ['climbing', 'uploading', 'running'].includes(x.mission.state); };
  function hideMenu() { $('#mapmenu').classList.remove('show'); if (targetMk && map && map.hasLayer(targetMk) && !flyHereActive()) targetMk.remove(); }

  // ---------------- place search (OpenStreetMap Nominatim, from this device) ----------------
  let searchTimer = null, results = [];
  function openSearch() { if (dview === 'fly' && G.main() !== 'map') G.setMain('map'); $('#search').classList.add('show'); setTimeout(() => $('#s-input').focus(), 60); }
  function closeSearch() { $('#search').classList.remove('show'); $('#s-input').blur(); }
  function showResults(list) {
    results = list;
    $('#s-results').innerHTML = list.length ? list.map((r, i) => `<button class="sr" data-i="${i}">${esc(r.name)}<small>${esc(r.detail)}</small></button>`).join('')
      : '<div class="sr muted">No places found</div>';
  }
  async function doSearch() {
    const q = $('#s-input').value.trim();
    if (q.length < 2) { $('#s-results').innerHTML = ''; return; }
    const m = q.match(/^\s*(-?\d{1,2}(?:\.\d+)?)\s*[,\s]\s*(-?\d{1,3}(?:\.\d+)?)\s*$/);
    if (m && Math.abs(+m[1]) <= 90 && Math.abs(+m[2]) <= 180) { showResults([{ name: 'Coordinates', detail: `${+m[1]}, ${+m[2]}`, lat: +m[1], lon: +m[2] }]); return; }
    $('#s-results').innerHTML = '<div class="sr muted">Searching…</div>';
    try {
      const r = await fetch('https://nominatim.openstreetmap.org/search?format=jsonv2&limit=6&q=' + encodeURIComponent(q), { headers: { Accept: 'application/json' } });
      const list = await r.json();
      if ($('#s-input').value.trim() !== q) return;
      showResults(list.map(x => ({ name: x.name || x.display_name.split(',')[0], detail: x.display_name, lat: +x.lat, lon: +x.lon, bbox: x.boundingbox })));
    } catch (e) { $('#s-results').innerHTML = '<div class="sr muted">Search needs internet on this device</div>'; }
  }

  // ---------------- PLAN: the drone's waypoint mission ----------------
  // At most 16 waypoints (the drone's manual, the official app). It turns home at its distance limit (from home),
  // so waypoints stay 30 m inside it; ~25 min of real flight on a full battery, 20 % kept for its own return.
  const MAX_WAYPOINTS = 16, LIMIT_MARGIN = 30, DEFAULT_DIST_LIMIT = 1500, RADIO_RANGE = 6000, FULL_FLIGHT_MIN = 25;
  const plan = { pts: [], alt: 30, speed: 4, hover: 2, sel: -1, markers: [] };
  function savePlan() { store.set('dplan', plan.pts); store.set('dplan.alt', plan.alt); store.set('dplan.speed', plan.speed); store.set('dplan.hover', plan.hover); }
  function addWaypoint(ll) {
    if (plan.pts.length >= MAX_WAYPOINTS) { toast('At most 16 waypoints (the drone\'s manual allows 16).', 'bad'); return; }
    plan.pts.push([+ll.lat.toFixed(7), +ll.lng.toFixed(7)]);
    plan.sel = -1;
    drawPlan(); savePlan();
  }
  function drawPlan() {
    if (!map) return;
    plan.markers.forEach(m => m.remove());
    const editable = inMode() && dview === 'plan';
    plan.markers = (inMode() && dview !== 'swarm' ? plan.pts : []).map((p, i) => {
      const m = window.L.marker(p, { draggable: editable, interactive: editable, zIndexOffset: 500,
        icon: window.L.divIcon({ className: '', html: `<div class="mk-wp dwp${i === plan.sel ? ' sel' : ''}${editable ? '' : ' dim'}"><b>${i + 1}</b></div>`, iconSize: [26, 26], iconAnchor: [13, 31] }) });
      m.on('drag', e => { const ll = e.target.getLatLng(); plan.pts[i] = [+ll.lat.toFixed(7), +ll.lng.toFixed(7)]; updatePlanLine(); updatePlanInfo(); });
      m.on('dragend', savePlan);
      m.on('click', () => selectWaypoint(plan.sel === i ? -1 : i));
      return m.addTo(map);
    });
    updatePlanLine();
    updatePlanInfo();
  }
  function selectWaypoint(i) { plan.sel = i; drawPlan(); if (i >= 0) map.panTo(plan.pts[i]); }
  function planStart() { const x = dr(); if (x && x.d.hasFix) return [x.d.lat, x.d.lon]; if (x && x.home) return [x.home.lat, x.home.lon]; return null; }
  function updatePlanLine() {
    if (!planLine) return;
    const st0 = planStart(), on = inMode() && dview !== 'swarm' && plan.pts.length;
    planLine.setLatLngs(on ? (st0 ? [st0].concat(plan.pts) : plan.pts) : []);
    showL(planLine, !!on);
  }
  function legs() { const s0 = planStart(); return plan.pts.map((p, i) => (i === 0 ? (s0 ? haversine(s0, p) : 0) : haversine(plan.pts[i - 1], p))); }
  function planHome() { const x = dr(); if (x && x.home) return [x.home.lat, x.home.lon]; if (x && x.d.hasFix) return [x.d.lat, x.d.lon]; return null; }
  function distCap(x) { const l = (x && x.limits) || {}; return l.dDist > 0 ? l.dDist : l.dist > 0 ? l.dist : DEFAULT_DIST_LIMIT; }
  function flightMinutesLeft(d) { return d && isNum(d.batPct) && d.batPct >= 0 ? Math.max(0, (d.batPct - 20) / 80 * FULL_FLIGHT_MIN) : null; }
  function missionStats() {
    const n = plan.pts.length, lg = legs(), home = planHome();
    const path = lg.reduce((a, b) => a + b, 0), back = home && n ? haversine(plan.pts[n - 1], home) : 0;
    let far = 0, farAt = 0;
    if (home) plan.pts.forEach((p, i) => { const d = haversine(home, p); if (d > far) { far = d; farAt = i; } });
    return { n, lg, path, back, far, farAt, secs: n ? (path + back) / plan.speed + plan.hover * n : 0, cap: distCap(dr()) };
  }
  const fmtMin = s => `${Math.floor(s / 60)}:${String(Math.round(s % 60)).padStart(2, '0')}`;
  function updatePlanInfo() {
    const m = missionStats(), n = m.n, lg = m.lg, x = dr();
    setText($('#dp-count'), n === 1 ? '1 waypoint' : `${n} waypoints`);
    const left = flightMinutesLeft(x && x.d), nb = t => t.replace(/ /g, ' ');
    const why = !n ? '' : m.far > m.cap - LIMIT_MARGIN ? 'beyond the limit' : left !== null && m.secs / 60 > left ? 'battery may not last' : '';
    setText($('#dp-sum'), n ? `${nb(fmtDist(m.path + m.back))} with the way home · ${fmtMin(m.secs)} min · farthest ${nb(fmtDist(m.far))} (limit ${nb(fmtDist(m.cap))})` + (why ? ` · ${why}` : '') : '-');
    setClass($('#dp-sum'), 'bad', !!why);
    $('#dwplist').innerHTML = n ? plan.pts.map((p, i) =>
      `<div class="wp${i === plan.sel ? ' sel' : ''}" data-i="${i}"><span class="n">${i + 1}</span><span class="d num">${i === 0 ? 'from the drone' : 'leg'} ${fmtDist(lg[i])}</span>` +
      `<button data-del="${i}" title="Delete">${icon('i-close').replace('class="i"', 'class="i sm"')}</button></div>`).join('')
      : '<div class="wp-empty">Tap the map to add waypoints</div>';
    setClass($('#dp-fly'), 'off', !n);
  }
  function fitPlan() {
    const pts = plan.pts.slice(), s0 = planStart();
    if (s0) pts.push(s0);
    const pr = inMode() && dview !== 'fly' ? { paddingTopLeft: [70, 60], paddingBottomRight: [panelW() + 30, 30], maxZoom: 18 } : { padding: [60, 60], maxZoom: 18 };
    if (pts.length > 1) map.fitBounds(pts, pr);
    else if (pts.length === 1) map.setView(pts[0], 17);
  }
  const panelW = () => { const p = $('#dplan'); return p && p.offsetWidth ? p.offsetWidth : 300; };
  function altCap(x) { const l = (x && x.limits) || {}; const lim = l.dAlt > 0 ? l.dAlt : l.alt > 0 ? l.alt : 120; return Math.max(5, Math.min(409, lim)); }
  function setAltMax(max) {
    const el = $('#dp-alt');
    if (+el.max === max) return;
    el.max = max;
    if (plan.alt > max) { plan.alt = max; savePlan(); }
    el.value = plan.alt;
    el.dispatchEvent(new Event('input'));
  }
  function missionReason(d) {
    if (d.armed !== 2) return 'Take off first: missions are flown from the air.';
    if (d.indoor === 1) return 'Missions need GPS mode: hold the GPS button on the remote for 3 s.';
    if (!d.gpsFine) return 'Waiting for a GPS fix.';
    return '';
  }
  function sendMission(points, alt, speed, hover) {
    request({ op: 'mission', drone: A, points, alt, speed, hover }, r => { if (r.error) toast(r.error, 'bad'); else toast('Uploading waypoints…', 'ok'); });
  }
  function flyPlan() {
    if (!plan.pts.length) { toast('Tap the map to add waypoints first.', 'bad'); return; }
    if (!ready(true)) return;
    const x = dr(), d = x.d, why = missionReason(d);
    if (why) { toast(why, 'bad'); return; }
    const m = missionStats(), n = m.n;
    if (m.far > m.cap - LIMIT_MARGIN) {
      toast(`Waypoint ${m.farAt + 1} is ${fmtDist(m.far)} from home, but the drone's distance limit is ${fmtDist(m.cap)} (waypoints must stay ${LIMIT_MARGIN} m inside it). Raise Max distance in Settings › Drone (up to 10 km).`, 'bad');
      return;
    }
    const warns = [], left = flightMinutesLeft(d), need = m.secs / 60;
    if (left !== null && need > left) warns.push(`It needs about ${Math.ceil(need)} min with the way home, but the battery (${d.batPct} %) has roughly ${Math.floor(left)} min left: the drone turns home on its own when the battery gets low.`);
    if (m.far > RADIO_RANGE) warns.push('Beyond about 6 km the remote loses the drone; it then flies home on its own.');
    if (plan.speed > 4 && m.far > 1000) warns.push('The official app always flies missions at 4 m/s; faster is not yet tested on this drone: watch its speed.');
    // The drone flies the waypoints itself (the ground station sends them and stays off the sticks, as in the drone
    // app 1.5: 2026-12-16 the 1.6 climb with the throttle stick went again). It never goes above its own maximum
    // altitude: confirmed (Settings › Drone) the drone link refuses a mission above it; not known, it is 30 m in the
    // drone's beginner mode, and the pilot's own climb stopped at 27 m on 2026-12-16.
    const l = x.limits || {}, maxAlt = l.dAlt > 0 ? l.dAlt : 0;
    if (!maxAlt && plan.alt > 30) warns.push(`The drone's maximum altitude is not known here: in its beginner mode it is 30 m, and it does not fly higher than that. For ${plan.alt} m, set Max altitude in Settings › Drone first (the drone answers what it accepts).`);
    G.confirmAction({ title: `${x.name}: fly ${n} waypoint${n > 1 ? 's' : ''}?`, icon: 'i-flag', kind: warns.length ? 'bad' : 'warn', label: 'Slide to start the mission',
      text: `At ${plan.alt} m and ${plan.speed} m/s: ${fmtDist(m.path)} along the waypoints, then ${fmtDist(m.back)} back home, about ${fmtMin(m.secs)} min. The drone flies them itself; Stop (left) ends it at any time, then you fly.`,
      warn: warns.join(' '), action: () => sendMission(plan.pts, plan.alt, plan.speed, plan.hover) });
  }
  function renderMission(x) {
    const m = (x && x.mission) || { state: 'idle', msg: '', total: 0, acked: 0 };
    const show = m.state !== 'idle' || !!m.msg;
    const cls = 'mstatus' + (show ? ' show' : '') + (m.state === 'failed' || m.state === 'cancelled' ? ' bad' : (m.state === 'running' || /finished/i.test(m.msg) ? ' ok' : ''));
    const msg = m.state === 'uploading' ? `Uploading waypoints ${m.acked}/${m.total}…` : m.msg;
    $('#dp-status').className = cls;
    setText($('#dp-msg'), msg || '');
    $('#dp-bar').style.display = m.state === 'uploading' ? '' : 'none';
    $('#dp-bar i').style.width = (m.total ? m.acked / m.total * 100 : 0) + '%';
    const fm = $('#flymission');
    fm.className = cls;
    setText($('#fm-msg'), msg ? `${x.name}: ${msg}` : '');
  }

  // ---------------- SWARM: both drones together ----------------
  // Pick up / down / left / right, then Start: both keep moving that way until Stop, then hold where they are. Left
  // and right are each drone's own (face both the same way before take-off). The drone link stops both by itself
  // when one has no live data, is not flying, returns home, has a critical battery, or its sticks move here.
  const sw = { follow: true, fitted: false, keys: {}, alertSeq: null, al: {} };
  const changed = (k, v) => { const j = JSON.stringify(v); if (sw.keys[k] === j) return false; sw.keys[k] = j; return true; };
  function swCall(cmd, arg) {
    request({ op: 'swarm', cmd, arg: arg === undefined ? null : arg }, r => { if (r.error) toast(r.error, 'bad'); });
  }
  function renderSwarm() {
    const sv = fresh() && S.swarm;
    setClass(G.app, 'no-swarm', !(fresh() && S.drones.length > 1));
    if (!sv) { setText($('#sw-conn'), link.open ? 'one drone on this link' : 'no drone link'); $('#sw-conn').className = 'bad'; return; }
    const live = sv.drones.filter(d => d.connected && d.fresh).length, ce = $('#sw-conn');
    setText(ce, live === sv.drones.length ? 'both drones connected' : live ? `${live} of ${sv.drones.length} drones connected` : 'no drone connected');
    ce.className = live === sv.drones.length ? 'ok' : live ? 'warn' : 'bad';
    if (changed('drones', [A, sv.drones.map(d => [d.connected, d.bridge, d.fresh, d.armed, d.flyMode, d.indoor, Math.round(d.alt * 10), d.batPct, d.lowBat, d.gpsNum, d.gpsFine, d.pilot, (d.blockers || [])[0] || ''])])) {
      $('#sw-drones').innerHTML = sv.drones.map((d, i) => {
        let t, c = '';
        if (!d.connected) { t = d.bridge ? 'Bridge OK · plug in and switch on the remote' : 'Waiting for its bridge (network)'; c = 'bad'; }
        else if (!d.fresh) { t = 'No signal from the drone'; c = 'bad'; }
        else {
          t = FLY_MODES[d.flyMode] || (d.armed === 2 ? 'Flying' : d.armed === 1 ? 'Motors on' : 'On the ground');
          t += d.indoor === 1 ? ' · ATTI' : d.indoor === 0 ? ' · GPS' : '';
          if (d.pilot) { t += ' · your sticks'; c = 'warn'; }
        }
        const bat = d.batPct >= 0 ? `<span class="${d.lowBat >= 1 || d.batPct < 25 ? 'bad' : ''}">${d.batPct}%</span>` : '-%';
        const vals = d.fresh ? `${f1(d.alt)} m · ${bat} · <span class="${d.gpsFine ? '' : 'bad'}">${d.gpsNum} sat</span>` : '';
        const why = d.fresh && d.armed !== 2 && d.blockers && d.blockers.length ? `<div class="why">⚠ ${esc(d.blockers[0])}</div>` : '';
        return `<div class="swdr${i === A ? ' on' : ''}" data-i="${i}" style="--c:${COLORS[i]}" title="Fly drone ${i + 1} (its camera, the sticks)">` +
          `<b>DRONE ${i + 1}</b><span class="vals num">${vals}</span><span class="st ${c}">${esc(t)}</span>${why}</div>`;
      }).join('');
    }
    $$('#dswarm .swdirs button').forEach(b => { setClass(b, 'on', b.dataset.dir === sv.dir); setClass(b, 'moving', !!sv.moving && b.dataset.dir === sv.dir); });
    const go = $('#sw-start'), label = sv.moving ? `Moving ${sv.dir}…` : 'Start';
    if (go.dataset.l !== label) { go.dataset.l = label; go.innerHTML = icon('i-play').replace('class="i"', 'class="i sm"') + esc(label); }
    setClass(go, 'off', !!sv.moving);
    const s2 = sv.status;
    $('#sw-status').className = 'mstatus' + (s2.msg ? ' show' : '') + (s2.state === 'stopped' ? ' bad' : s2.state === 'idle' ? ' ok' : '');
    setText($('#sw-msg'), s2.msg || '');
  }
  /** Alerts (why the motors did not start...) of every drone, and the swarm's own, once each, as toasts. */
  function alerts() {
    if (!fresh()) return;
    S.drones.forEach((x, i) => {
      const al = x.alert, k = i;
      if (!al) return;
      if (sw.al[k] === undefined || al.seq < sw.al[k]) { sw.al[k] = al.seq; return; }
      if (al.seq === sw.al[k]) return;
      sw.al[k] = al.seq;
      if (al.text && (inMode() || al.kind !== 'ok')) toast(`${x.name}: ${al.text}`, al.kind === 'ok' ? 'ok' : 'bad');
    });
    const a = S.swarm && S.swarm.alert;
    if (!a) return;
    if (sw.alertSeq === null || a.seq < sw.alertSeq) sw.alertSeq = a.seq;
    else if (a.seq !== sw.alertSeq) { sw.alertSeq = a.seq; if (a.text) toast(a.text, a.kind === 'ok' ? 'ok' : 'bad'); }
  }
  function swFit(force) {
    if (!fresh() || !map) return;
    const pts = S.drones.filter(x => x.d.hasFix && x.d.fresh).map(x => [x.d.lat, x.d.lon]);
    if (!pts.length) return;
    const b = window.L.latLngBounds(pts), sz = map.getSize(), pw = panelW() + 40;
    const pad = { paddingTopLeft: [110, 70], paddingBottomRight: [pw, 40], maxZoom: 19 };
    if (force || !sw.fitted) { map.fitBounds(b.pad(0.5), pad); sw.fitted = true; return; }
    const free = window.L.latLngBounds(map.containerPointToLatLng([110, 70]), map.containerPointToLatLng([sz.x - pw, sz.y - 40]));
    if (!free.contains(b)) map.fitBounds(b.pad(0.5), pad);
  }

  // ---------------- views: FLY (the sticks, the camera), PLAN (the mission), SWARM (both) ----------------
  function setView(v) {
    if (v === dview) return;
    const was = dview;
    if (was === 'fly' && v !== 'fly') { mainBefore = G.main(); releaseSticks(true); }
    dview = v;
    setClass(G.app, 'dview-fly', v === 'fly');
    setClass(G.app, 'dview-plan', v === 'plan');
    setClass(G.app, 'dview-swarm', v === 'swarm');
    hideMenu(); closeSearch();
    if (v === 'fly') { G.setMain(mainBefore || 'video'); follow = true; setClass($('#mt-follow'), 'active', true); }
    else {
      G.setMain('map');
      if (v === 'plan') setTimeout(fitPlan, 60);
      else { sw.follow = true; sw.fitted = false; setTimeout(() => swFit(true), 60); }
    }
    drawPlan();
    render();
  }
  function pickDrone(i) {
    if (!fresh() || i < 0 || i >= S.drones.length) { if (link.open) toast(`No drone ${i + 1} on this link.`, 'bad'); return; }
    if (i !== A) {
      releaseSticks(true);                     // the other drone is never left with a held stick
      A = i;
      store.set('drone.active', A);
      trailPts.length = 0;
      if (trail) trail.setLatLngs([]);
      sw.keys = {};
      toast(`Flying ${S.drones[i].name}`, 'ok', 1400);
    }
    if (dview === 'swarm') setView('fly');
    render();
  }

  // ---------------- settings: the drone part ----------------
  const LIM = {
    alt: { el: '#lim-alt', min: 10, max: 5000, def: 120, step: v => (v < 200 ? 10 : v < 1000 ? 50 : 100) },
    dist: { el: '#lim-dist', min: 20, max: 10000, def: 1500, step: v => (v < 1000 ? 50 : v < 5000 ? 100 : 500) },
    rth: { el: '#lim-rth', min: 20, max: 120, def: 30, step: () => 5 }
  };
  const limIn = k => $('input', $(LIM[k].el));
  function limVal(k) { const v = Math.round(+limIn(k).value); return isFinite(v) && limIn(k).value !== '' ? v : LIM[k].def; }
  function limShow(k, v) {
    const L = LIM[k];
    v = Math.max(L.min, Math.min(L.max, Math.round(v)));
    limIn(k).value = v;
    setClass($(L.el), 'high', (k === 'alt' && v > 120) || (k === 'dist' && v > RADIO_RANGE));
  }
  function fillLimits() {
    const l = (dr() && dr().limits) || {};
    limShow('alt', l.alt || l.dAlt || LIM.alt.def);
    limShow('dist', l.dist || l.dDist || LIM.dist.def);
    limShow('rth', l.rth || l.dRth || LIM.rth.def);
  }
  function renderSettings() {
    const x = dr();
    setText($('#dset-who'), x ? `${x.name} · ${x.spec}` : link.open ? '-' : 'no drone link');
    setClass($('#dset-flog'), 'on', x ? !!x.flightLog : dcfg.flog);
    setClass($('#dset-video'), 'on', x ? !!x.link.videoOn : true);
    const v = x && x.video || {};
    setText($('#dset-vinfo'), v.active ? `${v.codec} ${v.w}×${v.h} · ${v.fps} fps from the drone${dv.how === 'rtc' ? ' · here as H.264 (WebRTC)' : dv.how === 'jpeg' ? ' · here as JPEG' : ''}` : 'From the drone\'s camera: none now.');
    setText($('#dset-fc'), x ? `${x.d.fc || 'not answered yet'}${x.handshake ? `  ·  handshake: ${x.handshake}` : ''}` : '-');
    const l = (x && x.limits) || {}, stl = $('#lim-status');
    let t, c = '';
    if (l.state === 'sending') { t = 'Sending to the drone…'; c = 'busy'; }
    else if (l.state === 'ok' || l.state === 'no-reply') { t = l.msg; c = l.state === 'ok' && !/answered/.test(l.msg) ? 'ok' : 'bad'; }
    else if (l.dAlt > 0) t = `The drone uses max altitude ${l.dAlt} m, max distance ${l.dDist} m, return altitude ${l.dRth} m.`;
    else if (l.alt > 0) t = `Kept on the DGX: ${l.alt} m, ${l.dist} m, return ${l.rth} m. Sent to the drone after each connection.`;
    else t = x ? 'Not set from here yet: the drone keeps the limits it has (from the official app, normally 120 m).' : '-';
    setText(stl, t);
    stl.className = 'limstat ' + c;
    const forbid = x && x.link.connected && x.d.fresh && x.d.forbid === 1;
    setText($('#nfz-text'), forbid ? 'The drone has a take-off block set by the official app for a no-fly zone. It refuses to start until cleared.'
      : 'None here: no no-fly-zone list is kept or sent to the drone.');
    $('#nfz-clear').hidden = !forbid;
    setClass($('.item.nfz'), 'on', !!forbid);
    const meter = (id, val) => { const el = $(id), f = isNum(val) ? (val - 127) / 127 : 0; el.style.left = (f < 0 ? 50 + f * 50 : 50) + '%'; el.style.width = Math.abs(f) * 50 + '%'; };
    if (x) { meter('#rx-roll', x.d.stRoll); meter('#rx-pitch', x.d.stPitch); meter('#rx-thr', x.d.stThr); meter('#rx-yaw', x.d.stYaw); }
    if (x && x.logV !== renderSettings.logV && $('#settings').classList.contains('show')) {
      renderSettings.logV = x.logV;
      request({ op: 'log', drone: A }, r => { if (r.data) { const b = $('#dlog'); b.textContent = r.data; b.scrollTop = b.scrollHeight; } });
    }
  }

  // ---------------- warnings (under the heading tape) ----------------
  function warnings() {
    const w = [], x = dr();
    if (!link.open) { w.push(['bad', 'No drone link (drone_link.sh on the DGX)']); return w; }
    if (!x) return w;
    const d = x.d;
    if (!x.link.connected) { w.push(['bad', `${x.name}: ${x.link.bridge ? 'no remote on its bridge: switch the remote on, check its USB cable' : 'its bridge does not answer'}`]); return w; }
    if (!d.fresh) { w.push(['bad', `${x.name}: no signal from the drone`]); return w; }
    if (d.lowBat === 3) w.push(['bad', 'Battery protection: forced landing']);
    else if (d.lowBat === 2) w.push(['bad', d.armed === 2 ? 'Battery low: returning home' : 'Battery very low']);
    else if (d.lowBat === 1) w.push(['', 'Low battery (drone)']);
    if (d.emergRth > 0 && d.emergRth < 255) w.push(['bad', `Emergency return home in ${d.emergRth} s`]);
    if (d.lowRth > 0 && d.lowRth < 255) w.push(['bad', `Low battery: returning home in ${d.lowRth} s`]);
    if (d.oaWarn) w.push(['bad', 'Obstacle ahead']);
    if (d.tempOver) w.push(['bad', 'Overheating']);
    if (d.currOver) w.push(['bad', 'Motor overload']);
    if (d.gale) w.push(['', 'Strong wind']);
    if (d.magErr) w.push(['bad', 'Compass error']);
    else if (d.magInt > (d.armed === 2 ? 300 : 150)) w.push(['', d.armed === 2 ? 'Magnetic interference' : 'Compass disturbed: move the drone']);
    else if (d.magCal) w.push(['', 'Compass needs calibration']);
    if (d.hLimit) w.push(['', 'Height limit reached']);
    if (d.dLimit) w.push(['', 'Distance limit reached']);
    if (d.forbid) w.push(['bad', 'No-fly block (Settings › Drone)']);
    if (d.indoor === 0 && !d.gpsFine && d.armed !== 2) w.push(['', `Waiting for GPS (${d.gpsNum} satellites)`]);
    if (d.remotePct >= 0 && d.remotePct < 20) w.push(['', `Remote battery ${d.remotePct}%`]);
    if (isNum(link.rtt) && link.rtt > 700) w.push(['', `Slow drone link (${Math.round(link.rtt)} ms): sticks may lag`]);
    return w;
  }

  // ---------------- render (app.js calls it 5 times a second, after its own) ----------------
  function onState() {
    alerts();
    if (!inMode()) return;
    const x = dr();
    if (x && x.link.connected && dcfg.limitsFilled !== A + ':' + (x.limits && x.limits.alt)) { dcfg.limitsFilled = A + ':' + (x.limits && x.limits.alt); if (!$('#settings').classList.contains('show')) fillLimits(); }
  }
  let lastFly = '', planKey = '';
  function render() {
    if (!G) return;
    watchRate();
    renderMap();
    setClass(G.app, 'drone-big', big && inMode());
    if (!inMode()) return;
    const x = dr(), d = x ? x.d : {}, l = x ? x.link : {}, live = !!(x && l.connected && d.fresh);
    // the status pill and the drone's sheet
    let txt, cls;
    if (!link.open) { txt = 'No drone link'; cls = 'bad'; }
    else if (!x) { txt = 'Drone link…'; cls = 'warn'; }
    else if (!l.connected) { txt = `D${A + 1} · ${l.bridge ? 'no remote' : 'no bridge'}`; cls = 'bad'; }
    else if (!d.fresh) { txt = `D${A + 1} · ${x.handshake === 'relay' || x.handshake === 'version' ? 'connecting…' : 'no signal'}`; cls = 'bad'; }
    else {
      txt = `D${A + 1} · ` + (FLY_MODES[d.flyMode] || (d.armed === 2 ? 'Flying' : d.armed === 1 ? 'Motors on' : 'Ready'));
      const m = d.indoor === 1 ? 'ATTI' : d.indoor === 0 ? 'GPS' : '';
      if (m) txt += ' · ' + m;
      cls = 'ok';
    }
    setText($('#state-text'), txt);
    $('#state-dot').className = 'dot ' + cls;
    renderSheet(x);
    // the fleet switch: D1 D2 SWARM
    $$('#fleet button[data-i]').forEach(b => {
      const i = b.dataset.i, sx = i === 'swarm';
      const y = !sx && fresh() ? S.drones[+i] : null;
      setClass(b, 'on', sx ? dview === 'swarm' : dview !== 'swarm' && +i === A);
      setClass(b, 'gone', !sx && fresh() && !y);
      const dot = $('.dot', b);
      if (dot) dot.className = 'dot ' + (!y ? '' : y.link.connected && y.d.fresh ? 'ok' : y.link.connected || y.link.bridge ? 'warn' : 'bad');
    });
    setClass($('#btn-dplan'), 'on', dview === 'plan');
    // the toolbar's numbers: the drone's
    setText($('#v-dsat'), live ? String(d.gpsNum) : '-');
    $('#st-dsat').className = 'stat dstat ' + (!live ? '' : d.gpsFine ? 'ok' : d.gpsNum >= 6 ? 'warn' : 'bad');
    const pct = live && d.batPct >= 0 ? d.batPct : null;
    setText($('#v-dbat'), pct == null ? '-' : String(pct));
    $('#dbat-fill').style.width = (pct == null ? 0 : Math.max(4, Math.min(100, pct))) + '%';
    $('#st-dbat').className = 'stat dstat ' + (pct == null ? '' : d.lowBat >= 1 ? 'bad' : pct >= 50 ? 'ok' : pct >= 25 ? 'warn' : 'bad');
    $('#st-dbat').title = live && d.batV > 0 ? `Drone battery ${d.batV.toFixed(1)} V` : 'Drone battery';
    const rc = l.connected && d.remotePct >= 0 ? d.remotePct : null;
    setText($('#v-drc'), rc == null ? '-' : String(rc));
    $('#st-drc').className = 'stat dstat ' + (rc == null ? '' : rc >= 43 ? 'ok' : rc >= 26 ? 'warn' : 'bad');
    setText($('#v-dtime'), live ? mmss(d.flightS) : '--:--');
    setText($('#v-link'), link.open && isNum(link.rtt) ? String(Math.round(link.rtt)) : '-');
    $('#st-link').className = 'stat ' + (!link.open ? 'bad' : isNum(link.rtt) ? (link.rtt < 300 ? 'ok' : 'warn') : '');
    $('#st-link').title = 'Link to the drones (round trip to the drone link on the DGX)';
    // the bottom readouts (and the phone's line under the tape)
    G.tele(1, 'ALT', live ? f1(d.alt) : '-', 'm');
    G.tele(2, 'DIST', live ? f0(d.dist) : '-', 'm');
    G.tele(3, 'H.SPD', live ? f1(d.hs) : '-', 'm/s');
    G.tele(4, 'V.SPD', live ? (d.vs > 0.05 ? '+' : '') + f1(d.vs) : '-', 'm/s');
    setText($('#dh-alt'), live ? f1(d.alt) : '-'); setText($('#dh-dist'), live ? f0(d.dist) : '-');
    setText($('#dh-hs'), live ? f1(d.hs) : '-'); setText($('#dh-vs'), live ? (d.vs > 0.05 ? '+' : '') + f1(d.vs) : '-');
    // heading tape and horizon
    const hdg = live ? ((d.yaw % 360) + 360) % 360 : null;
    $('#tape-strip').style.transform = `translateX(${-(hdg || 0) * G.PX_DEG}px)`;
    setText($('#tape-box'), hdg == null ? '-' : String(Math.round(hdg) % 360).padStart(3, '0') + '° ' + G.CARD[Math.round(hdg / 45) % 8]);
    $('#horizon').style.transform = live ? `rotate(${-d.roll}deg) translateY(${Math.max(-60, Math.min(60, d.pitch * 3.2))}px)` : '';
    // the left buttons
    const flyKey = live && d.armed === 2 ? 'land' : 'takeoff';
    if (flyKey !== lastFly) {
      lastFly = flyKey;
      const b = $('#d-fly');
      b.className = 'act dact ' + (flyKey === 'land' ? 'land' : 'primary');
      b.innerHTML = `<div class="c">${icon(flyKey === 'land' ? 'i-land' : 'i-takeoff')}</div><span>${flyKey === 'land' ? 'Land' : 'Take off'}</span>`;
    }
    setClass($('#d-fly'), 'off', !live);
    setClass($('#d-rth'), 'off', !live || !!rthReason(d));
    setClass($('#d-stop'), 'off', !l.connected);
    // the camera's buttons
    const cam = x ? x.cam || {} : {};
    setClass($('#d-record'), 'on', !!cam.rec);
    setText($('#d-rectime'), cam.rec ? mmss(cam.recS) + (cam.log ? ' · LOG' : '') : '');
    setText($('#d-gpos'), live && d.gimbalPos >= 0 ? `TILT ${d.gimbalPos}` : 'GIMBAL');
    $$('#camtools button.lbl').forEach(b => setClass(b, 'active', big ? b.dataset.v === 'drone' : b.dataset.v === G.cfg.cam));
    setText($('#cam-drone'), `D${A + 1}`);
    // the sticks: dimmed without a live drone
    $$('.dstick').forEach(el => setClass(el, 'off', !live));
    // warnings
    const w = warnings(), wk = w.map(z => z.join(':')).join('|');
    if (wk !== render.wk) { render.wk = wk; $('#warnings').innerHTML = w.map(([k, t]) => `<div class="chip ${k}">${icon('i-warn')}${esc(t)}</div>`).join(''); }
    // the plan and the swarm
    if (x) setAltMax(altCap(x));
    const pk = `${A}|${distCap(x)}|${x && x.home ? x.home.lat.toFixed(5) + ',' + x.home.lon.toFixed(5) : ''}|${Math.round((d.batPct || 0) / 5)}`;
    if (pk !== planKey) { planKey = pk; updatePlanInfo(); }
    renderMission(x);
    renderSwarm();
    if ($('#settings').classList.contains('show')) renderSettings();
    // the picture
    videoWatch();
    const vlive = now() - dv.last < 3000;
    const why = !link.open ? 'no drone link' : !x ? '' : !l.connected ? noLinkWhy(x)
      : !l.videoOn ? 'video off (Settings › Drone)' : !(x.video && x.video.active) ? 'the drone sends no video'
      : dv.how === 'rtc' ? `H.264 over WebRTC (MediaMTX on the DGX, port ${G.RTC_PORT}): opening…` : dv.how === 'jpeg' ? `JPEG from the drone link${dv.why ? ` (WebRTC: ${dv.why})` : ''}` : '';
    if (big) {
      $('#novideo').style.display = vlive ? 'none' : '';
      setText($('#nv-text'), `${x ? x.name.toUpperCase() : 'DRONE'} · NO VIDEO`);
      setText($('#nv-sub'), why);
      setClass($('#videowrap'), 'h264', dv.how === 'rtc' && vlive);
    } else {
      $('#v2-none').style.display = vlive ? 'none' : '';
      setText($('#v2-why'), !link.open ? 'NO DRONE LINK' : !x || !l.connected ? 'NO DRONE' : 'NO VIDEO');
      setText($('#v2-name'), x ? x.name.toUpperCase() : 'DRONE');
      $('#pip2').title = 'The drone\'s camera. Tap: show it big (the UGV\'s camera goes small)';
    }
  }
  function renderSheet(x) {
    if (!$('#dsheet').classList.contains('show')) return;
    const d = x ? x.d : {}, live = !!(x && x.link.connected && d.fresh);
    $$('#dmode-pos button').forEach(b => setClass(b, 'on', live && b.dataset.v === String(d.indoor)));
    $$('#dmode-speed button').forEach(b => setClass(b, 'on', live && b.dataset.v === String(d.sport || 0)));
    setText($('#dmode-now'), !x ? (link.open ? '-' : 'No drone link: is drone_link.sh running on the DGX?') : !live ? `${x.name}: not connected to the drone`
      : d.indoor === 1 ? 'Attitude: holds altitude only, drifts with wind. Indoor use.'
      : `GPS: holds position. ${d.gpsNum} satellites${d.gpsFine ? ', fix OK' : ', no fix yet'}.`);
    setText($('#dmode-link'), !link.open ? `${link.url || '-'}: no answer` : `${link.url}${isNum(link.rtt) ? ` · ${Math.round(link.rtt)} ms` : ''}`);
    setText($('#dmode-bridge'), x ? `${bridgeIp(x)} · ${x.link.connected ? 'remote connected' : x.link.bridge ? 'bridge up, no remote on its USB' : 'bridge not answering'}` : '-');
    setText($('#dmode-video'), x && x.video && x.video.active ? `${x.video.codec} ${x.video.w}×${x.video.h} ${x.video.fps} fps · here: ${dv.how === 'rtc' ? 'H.264 (WebRTC)' : dv.how === 'jpeg' ? 'JPEG' : 'not shown'}` : 'none');
  }

  // ---------------- hooks for app.js ----------------
  /** The mode changed (to DRONE, or from it). */
  DRONE.onMode = m => {
    if (!G) return;
    if (m !== 'drone') { releaseSticks(true); closeSheet(); hideMenu(); closeSearch(); dvClose(); dv.drone = -1; dv.how = ''; }
    setClass(G.app, 'dview-fly', dview === 'fly');
    setClass(G.app, 'dview-plan', dview === 'plan');
    setClass(G.app, 'dview-swarm', dview === 'swarm');
    setClass(G.app, 'drone-big', big && m === 'drone');
    labelSticks();
    if (m === 'drone' && dview !== 'fly') G.setMain('map');
    drawPlan();
    watchRate();
  };
  /** E-STOP in DRONE mode: the drones hover (the UGV stops as well, as in every mode). */
  DRONE.estop = () => {
    releaseSticks(true);
    if (!inMode() || !link.open || !fresh()) return;
    if (S.swarm) swCall('stopAll');
    else run('cancel', '', A);
    toast('E-STOP: the drones hover (Stop), the UGV stops.', 'bad');
  };
  DRONE.big = () => big;
  DRONE.swap = () => { setBig(!big); toast(big ? `${(dr() || { name: 'Drone' }).name}'s camera` : G.camName(G.cfg.cam), '', 1400); };
  DRONE.showDrone = () => setBig(true);
  DRONE.showUgv = () => setBig(false);
  DRONE.follow = () => { follow = true; setClass($('#mt-follow'), 'active', true); centerOnDrone(17); };
  DRONE.fit = () => {
    const pts = [];
    if (fresh()) S.drones.forEach(x => { if (x.d.hasFix) pts.push([x.d.lat, x.d.lon]); });
    plan.pts.forEach(p => pts.push(p));
    const u = G.ugv();
    if (u) pts.push([u.lat, u.lon]);
    if (pts.length > 1) map.fitBounds(window.L.latLngBounds(pts), { padding: [60, 60], maxZoom: 18 });
    else if (pts.length === 1) map.setView(pts[0], 17);
    else toast('No drone or UGV position yet.');
  };
  DRONE.search = openSearch;
  /** The map's Clear: the drone's trail too. */
  DRONE.clearTrail = () => { trailPts.length = 0; if (trail) trail.setLatLngs([]); };
  function openSheet() { $('#dsheet').classList.add('show'); renderSheet(dr()); }
  function closeSheet() { $('#dsheet').classList.remove('show'); }
  DRONE.sheet = () => ($('#dsheet').classList.contains('show') ? closeSheet() : openSheet());
  DRONE.linkUp = () => link.open;
  /** The drones in the air, by name ("Drone 1 and Drone 2"), or ''. */
  DRONE.flying = () => fresh() ? S.drones.filter(x => x.link.connected && x.d.fresh && x.d.armed === 2).map(x => x.name).join(' and ') : '';
  DRONE.render = render;
  DRONE.reconnect = connect;
  DRONE.back = () => {
    if ($('#dsheet').classList.contains('show')) { closeSheet(); return true; }
    if ($('#search').classList.contains('show')) { closeSearch(); return true; }
    if ($('#mapmenu').classList.contains('show')) { hideMenu(); return true; }
    if (dview !== 'fly') { setView('fly'); return true; }
    return false;
  };

  DRONE.init = g => {
    G = g;
    ({ $, $$, setText, setClass, icon, toast, now, store, isNum, fmtDist, haversine } = g);
    dcfg.mode = store.get('drone.stickMode', 2); dcfg.sens = store.get('drone.sens', 0.55);
    dcfg.host = store.get('drone.host', ''); dcfg.port = +store.get('drone.port', DPORT) || DPORT;
    dcfg.flog = true;
    A = store.get('drone.active', 0);
    big = store.get('drone.big', true);
    plan.pts = store.get('dplan', []); plan.alt = store.get('dplan.alt', 30); plan.speed = store.get('dplan.speed', 4); plan.hover = store.get('dplan.hover', 2);

    // flight
    $('#d-fly').onclick = actFly;
    $('#d-rth').onclick = actRth;
    $('#d-stop').onclick = actStop;
    $('#set-motors').onclick = () => { G.closeSettings(); actMotors(); };
    $('#set-beep').onclick = () => { if (ready(true)) run('beep', 'Beeping'); };
    // the drone's sheet (from the status pill)
    $('#dmode-x').onclick = closeSheet;
    $$('#dmode-pos button').forEach(b => { b.onclick = () => toast(b.dataset.v === '1'
      ? 'Attitude mode: hold the GPS button on the remote for 3 s (rear light flashes blue).' : 'GPS mode: hold the GPS button on the remote for 3 s again. Needs open sky.'); });
    $$('#dmode-speed button').forEach(b => { b.onclick = () => toast('Speed: press the speed button on the remote.'); });
    $('#dmode-rth').onclick = () => { closeSheet(); actRth(); };
    $('#dmode-stop').onclick = () => { closeSheet(); actStop(); };
    $('#dmode-land').onclick = () => { closeSheet(); if (dr() && dr().d.armed === 2) actFly(); else toast('The drone is not flying.', 'bad'); };
    // the sticks
    makeStick($('#dstick-l'), 'l');
    makeStick($('#dstick-r'), 'r');
    labelSticks();
    // the camera
    $('#d-shutter').onclick = () => {
      if (!ready(false)) return;
      request({ op: 'command', drone: A, name: 'photo' }, r => {
        if (r.error) { toast(r.error, 'bad'); return; }
        const f = $('#flash'); f.classList.remove('go'); void f.offsetWidth; f.classList.add('go');
        toast('Photo: on the drone\'s SD card, and a copy on the DGX.', 'ok', 1800);
      });
    };
    $('#d-record').onclick = () => {
      if (!ready(false)) return;
      const rec = dr() && dr().cam && dr().cam.rec;
      request({ op: 'command', drone: A, name: 'record' }, r => {
        if (r.error) toast(r.error, 'bad');
        else toast(rec ? 'Recording stopped: the video is on the drone\'s SD card and on the DGX (~/Pindad UGV-UAV).'
          : `Recording: the drone's SD card, an MP4 on the DGX${dr() && dr().flightLog ? ', and the flight log (position, height, heading) for the map' : ' (video only: the flight log is off in Settings)'}.`, 'ok');
      });
    };
    holdButton($('#d-gup'), 'gimbalUp', 250);
    holdButton($('#d-gdown'), 'gimbalDown', 250);
    holdButton($('#d-yl'), 'yawLeft', 300);
    holdButton($('#d-yr'), 'yawRight', 300);
    // the picture
    onVideoFrame($('#dvrtc'));
    onVideoFrame($('#d2rtc'));
    // the fleet switch, PLAN
    $$('#fleet button[data-i]').forEach(b => { b.onclick = () => { if (b.dataset.i === 'swarm') setView(dview === 'swarm' ? 'fly' : 'swarm'); else pickDrone(+b.dataset.i); }; });
    $('#btn-dplan').onclick = () => setView(dview === 'plan' ? 'fly' : 'plan');
    // the map
    initMap();
    $('#mm-x').onclick = hideMenu;
    $('#mm-go').onclick = () => {
      const ll = menuLL;
      $('#mapmenu').classList.remove('show');
      if (!ll || !ready(true)) { hideMenu(); return; }
      const x = dr(), why = missionReason(x.d);
      if (why) { toast(why, 'bad'); hideMenu(); return; }
      const alt = Math.max(5, Math.min(altCap(x), Math.round(x.d.alt || 0))), d = haversine([x.d.lat, x.d.lon], [ll.lat, ll.lng]);
      G.confirmAction({ title: `${x.name}: fly to this point?`, icon: 'i-flag', kind: 'warn', label: 'Slide to fly there',
        text: `${fmtDist(d)} away, at the current altitude (${alt} m), ${plan.speed} m/s. Stop (left) ends it at any time.`,
        action: () => sendMission([[+ll.lat.toFixed(7), +ll.lng.toFixed(7)]], alt, plan.speed, 0) });
    };
    // search
    $('#dpt-search').onclick = openSearch;
    $('#s-x').onclick = closeSearch;
    $('#s-input').addEventListener('input', () => { clearTimeout(searchTimer); searchTimer = setTimeout(doSearch, 500); });
    $('#s-input').addEventListener('keydown', e => { if (e.key === 'Enter') { clearTimeout(searchTimer); doSearch(); } if (e.key === 'Escape') closeSearch(); });
    $('#s-results').addEventListener('click', e => {
      const row = e.target.closest('[data-i]');
      if (!row) return;
      const r = results[+row.dataset.i];
      follow = false; setClass($('#mt-follow'), 'active', false);
      if (r.bbox) map.fitBounds([[+r.bbox[0], +r.bbox[2]], [+r.bbox[1], +r.bbox[3]]], { maxZoom: 18 }); else map.setView([r.lat, r.lon], 17);
      if (searchPin) searchPin.remove();
      searchPin = window.L.marker([r.lat, r.lon], { interactive: false, icon: window.L.divIcon({ className: '', html: '<div class="mk-search"></div>', iconSize: [18, 18], iconAnchor: [9, 22] }) }).addTo(map);
      closeSearch();
    });
    // PLAN
    const el = $('#dp-alt');
    const show = () => { el.style.setProperty('--p', ((el.value - el.min) / (el.max - el.min) * 100) + '%'); setText($('#dp-alt-v'), String(el.value)); };
    el.value = plan.alt; show();
    el.addEventListener('input', () => { plan.alt = +el.value; show(); updatePlanInfo(); savePlan(); });
    const stepper = (id, key, min, max) => {
      const box = $(id), val = $('b', box), sh = () => setText(val, String(plan[key]));
      $$('button', box).forEach(b => { b.onclick = () => { plan[key] = Math.max(min, Math.min(max, plan[key] + +b.dataset.d)); sh(); updatePlanInfo(); savePlan(); }; });
      sh();
    };
    stepper('#dp-speed', 'speed', 1, 10);
    stepper('#dp-hover', 'hover', 0, 30);
    $('#dwplist').addEventListener('click', e => {
      const del = e.target.closest('[data-del]');
      if (del) { plan.pts.splice(+del.dataset.del, 1); plan.sel = -1; drawPlan(); savePlan(); return; }
      const row = e.target.closest('.wp');
      if (row) selectWaypoint(+row.dataset.i === plan.sel ? -1 : +row.dataset.i);
    });
    $('#dpt-undo').onclick = () => { if (plan.sel >= 0) plan.pts.splice(plan.sel, 1); else plan.pts.pop(); plan.sel = -1; drawPlan(); savePlan(); };
    $('#dpt-clear').onclick = () => {
      if (!plan.pts.length) return;
      plan.pts = []; plan.sel = -1; drawPlan(); savePlan();
      if (link.open) send({ op: 'clearMission', drone: A });
      toast('Waypoints cleared');
    };
    $('#dpt-fit').onclick = fitPlan;
    $('#dpt-drone').onclick = () => centerOnDrone(17);
    $('#dpt-layer').onclick = G.toggleLayer;
    $('#dp-fly').onclick = flyPlan;
    $('#dp-close').onclick = () => setView('fly');
    // SWARM
    $('#sw-drones').addEventListener('click', e => { const r = e.target.closest('[data-i]'); if (r) { pickDrone(+r.dataset.i); setView('fly'); } });
    $$('#dswarm .swdirs button').forEach(b => { b.onclick = () => { $$('#dswarm .swdirs button').forEach(z => setClass(z, 'on', z === b)); swCall('dir', b.dataset.dir); }; });
    $('#sw-start').onclick = () => swCall('start');
    $('#sw-halt').onclick = () => swCall('stop');
    $('#sw-close').onclick = () => setView('fly');
    $('#sw-takeoff').onclick = () => {
      if (!fresh() || !S.swarm) { toast('Two drones are needed on the drone link.', 'bad'); return; }
      const b = S.swarm.drones.filter(z => z.blockers && z.blockers.length).map(z => `${z.name}: ${z.blockers.join(' ')}`).join(' ');
      G.confirmAction({ title: 'Take off both drones?', icon: 'i-takeoff', kind: b ? 'bad' : 'ok', label: 'Slide to take off both',
        text: 'Both start their motors, take off and hover at about 2 m. Keep the area around both clear.', warn: b, action: () => swCall('takeoff') });
    };
    $('#sw-land').onclick = () => G.confirmAction({ title: 'Land both drones?', icon: 'i-land', kind: 'warn', label: 'Slide to land both',
      text: 'Both descend where they are and stop their motors. Make sure the ground below both is clear.', action: () => swCall('land') });
    $('#sw-rth').onclick = () => G.confirmAction({ title: 'Both return home?', icon: 'i-home', kind: 'warn', label: 'Slide to return home',
      text: 'Each climbs to its return-home altitude, flies back to where it took off and lands. Check that their ways home do not cross.', action: () => swCall('rth') });
    $('#sw-stopall').onclick = () => swCall('stopAll');
    $('#swt-fit').onclick = () => { sw.follow = true; swFit(true); };
    map.on('dragstart', () => { if (dview === 'swarm') sw.follow = false; });
    // settings: the drone part
    const seg = (id, key, cast, apply) => {
      const btns = $$(id + ' button'), mark = () => btns.forEach(b => setClass(b, 'on', cast(b.dataset.v) === dcfg[key]));
      btns.forEach(b => { b.onclick = () => { dcfg[key] = cast(b.dataset.v); apply(); mark(); }; });
      mark();
    };
    seg('#dset-mode', 'mode', Number, () => { store.set('drone.stickMode', dcfg.mode); labelSticks(); });
    seg('#dset-sens', 'sens', Number, () => store.set('drone.sens', dcfg.sens));
    $('#dset-flog').onclick = () => {
      const on = !$('#dset-flog').classList.contains('on');
      if (!link.open) { toast('No drone link: the setting is on the DGX.', 'bad'); return; }
      setClass($('#dset-flog'), 'on', on);
      request({ op: 'set', drone: A, key: 'flightLog', value: on ? '1' : '0' }, r => {
        if (r.error) toast(r.error, 'bad');
        else toast(on ? 'Flight log ON: each recording also keeps the drone\'s position, height, heading and gimbal (for the map).' : 'Flight log OFF: recordings are the video only.', 'ok');
      });
    };
    $('#dset-video').onclick = () => {
      const on = !$('#dset-video').classList.contains('on');
      setClass($('#dset-video'), 'on', on);
      request({ op: 'set', drone: A, key: 'video', value: on ? '1' : '0' }, r => { if (r.error) toast(r.error, 'bad'); });
    };
    Object.keys(LIM).forEach(k => {
      const L = LIM[k];
      $$('button', $(L.el)).forEach(b => {
        b.onclick = () => { const v = limVal(k), dd = +b.dataset.d, s = L.step(dd > 0 ? v : v - 1); limShow(k, dd > 0 ? Math.floor(v / s) * s + s : Math.ceil(v / s) * s - s); };
      });
      limIn(k).addEventListener('change', () => limShow(k, limVal(k)));
    });
    $('#lim-apply').onclick = () => {
      if (!ready(true)) return;
      ['alt', 'dist', 'rth'].forEach(k => limShow(k, limVal(k)));
      const alt = limVal('alt'), dist = limVal('dist'), rth = limVal('rth');
      if (rth > alt) { toast('The return-home altitude cannot be above the max altitude.', 'bad'); return; }
      const warns = [];
      if (alt > 120) warns.push('Above 120 m: most countries limit drones to 120 m and keep them away from airports. The battery and the remote\'s range decide how high it can really go and still come back. Missions fly at most 409 m high.');
      if (dist > RADIO_RANGE) warns.push('Beyond about 6 km the remote loses the drone (its range in open country); the drone then flies home on its own.');
      G.confirmAction({ title: `${dr().name}: set the flight limits?`, icon: 'i-warn', kind: warns.length ? 'bad' : 'warn', label: 'Slide to set the limits',
        text: `Max altitude ${alt} m, max distance ${fmtDist(dist)}, return-home altitude ${rth} m. The drone answers with the limits it accepts.`,
        warn: warns.join(' '),
        action: () => request({ op: 'limits', drone: A, alt, dist, rth }, r => { if (r.error) toast(r.error, 'bad'); else toast('Sending the limits to the drone…', 'ok'); }) });
    };
    $('#nfz-clear').onclick = () => {
      if (!ready(true)) return;
      G.confirmAction({ title: 'Clear the no-fly block?', icon: 'i-warn', kind: 'bad', label: 'Slide to clear the block',
        text: 'The official app blocks take-off where its no-fly-zone list says flying is not allowed. This sends the same signal it uses to lift the block.',
        warn: 'You are responsible for staying out of restricted airspace: airports, military and government areas.',
        action: () => run('clearNoFly', 'Clearing the no-fly block…') });
    };
    $('#dset-port').value = dcfg.port;
    $('#dset-port').addEventListener('change', e => { const p = +e.target.value; if (p > 0 && p < 65536) { dcfg.port = p; store.set('drone.port', p); connect(); } else e.target.value = dcfg.port; });
    G.onSettings(() => { fillLimits(); renderSettings.logV = -1; renderSettings(); });
    G.onHost(connect);
    // the space bar in SWARM: stop both (the E-STOP does that in every view, the UGV too)
    setClass(G.app, 'dview-fly', true);
    connect();
    setInterval(() => { if (!link.ws && hostOf()) connect(); }, 5000);
    DRONE.onMode(G.cfg.mode);
    render();
  };
})();
