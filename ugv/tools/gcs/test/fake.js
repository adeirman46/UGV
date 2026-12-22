// A fake rosbridge (and vehicle) inside the page: no network, nothing reaches the live stack.
(() => {
  const P = window.__PRESET || {};
  localStorage.setItem('ugv.host', JSON.stringify('127.0.0.1'));
  localStorage.setItem('ugv.rtc', 'false');
  if (!localStorage.getItem('ugv.__init')) {
    localStorage.setItem('ugv.__init', '1');
    localStorage.setItem('ugv.mode', JSON.stringify(P.mode || 'teleop'));
    localStorage.setItem('ugv.panel', JSON.stringify(P.panel || 'open'));
    localStorage.setItem('ugv.cam', JSON.stringify('front'));
    if (P.camwin) localStorage.setItem('ugv.camwin', JSON.stringify(P.camwin));
  }
  window.__sent = [];
  window.__subs = {};
  window.__state = {
    drive: { mode: 'HOLD', estop: false, engaging: false, source: 'hold', firmware: 'auto', auto_ready: true, auto_problems: [], events: [],
      teensy: { connected: true, host: true, armed: true, gear: 'D', st: 'ARMED', rx: true, fw: 'auto', hlim: 50, lim: 50, thr: 0,
        pid: { mode: 'PID', tgt: '3.0', kmh: '2.9' } },
      sent: { gear: 'D', thr: 0, steer: 0, speed: 0, rotate: 0 }, odom: { v: 0.8, w: 0 } },
    mission: { state: 'IDLE', message: '', vehicle: { fix: true, lat: -6.93503, lon: 107.65045, heading: 40, hacc: 1.1, speed: 0.8 },
      progress: {}, home: [-6.9352, 107.6502], subgoal: null },
  };
  const S = window.__state;
  // D / S (2026-12-17): the drive node's driver lock (ugv_drive/driver_lock.py); P.oldDrive: a drive node without it
  if (!P.oldDrive) { S.drive.driver = null; S.drive.driver_lock = true; }
  // The heading calibration (2026-12-17): mission_node's heading_cal, ugv_fcu taking /ugv/fcu/mag_cal_yaw. P.hcal:
  // 'ok' done already; 'old' an older mission node (no heading_cal: the console checks the heading itself); 'fail'
  // the V6X refuses (no GPS); else not calibrated yet, and a calibration takes (PX4 sets the compass, it holds).
  const HC0 = { required: true, yaw: null, err: null, heading: null, age_s: null, tol_deg: 10, why: '', fcu: '' };
  if (P.hcal !== 'old') S.mission.heading_cal = P.hcal === 'ok' ? Object.assign({}, HC0, { state: 'ok', yaw: 40, err: 0, heading: 40, age_s: 30 })
    : Object.assign({}, HC0, { state: 'none' });
  // ---- a fake drone link (drone_link.sh, ws://<DGX>:9092/ws): two drones, the swarm, as the DGX would answer ----
  const base = [-6.93530, 107.65080];
  const drone = (i, name) => ({ name, spec: `tcp://192.168.50.${i ? 4 : 2}:9000`,
    link: { connected: 1, present: 1, bridge: 1, rx: 0, pcControl: 0, videoOn: 1 },
    d: { fresh: 1, armed: 0, flyMode: 0, indoor: 0, gpsNum: 14, gpsFine: 1, hasFix: 1, lat: base[0] + i * 0.0002, lon: base[1] + i * 0.0003,
      alt: 0, dist: 0, hs: 0, vs: 0, roll: 0, pitch: 0, yaw: 30 + i * 40, batV: 11.6, batPct: 82 - i * 9, lowBat: 0, remotePct: 64,
      flightS: 0, gimbalPos: 20, fc: 'HF-SH-F22N7R406.024.0509', stRoll: 127, stPitch: 127, stThr: 127, stYaw: 127, sport: 0 },
    home: { lat: base[0] + i * 0.0002, lon: base[1] + i * 0.0003 }, mission: { state: 'idle', msg: '', total: 0, acked: 0 },
    limits: { state: 'idle', msg: '' }, alert: { seq: 0, text: '', kind: '' }, blockers: [], cam: { rec: 0, recS: 0, log: 0 },
    handshake: 'ok', media: { uri: '', mime: '', at: 0, rec: 0 }, video: { codec: 'H.265', w: 1280, h: 720, fps: 30, active: 1, dropped: 0 },
    jpeg: 0, flightLog: 1, logV: 1 });
  window.__drone = { up: !(P.droneDown), drones: [drone(0, 'Drone 1'), drone(1, 'Drone 2')],
    swarm: { dir: 'up', moving: 0, status: { state: 'idle', msg: '' }, alert: { seq: 0, text: '', kind: '' } } };
  if (P.oneDrone) window.__drone.drones[1].link = { connected: 0, present: 0, bridge: 0, rx: 0, pcControl: 0, videoOn: 1 };
  window.__dsent = [];
  const DZ = window.__drone;
  const dstate = () => ({ t: 'state', at: Date.now() / 1000, drones: DZ.drones,
    swarm: { drones: DZ.drones.map(x => Object.assign({ name: x.name, link: x.spec, connected: x.link.connected, bridge: x.link.bridge,
      pilot: 0, blockers: x.blockers, alert: x.alert }, x.d)), dir: DZ.swarm.dir, moving: DZ.swarm.moving, status: DZ.swarm.status, alert: DZ.swarm.alert } });
  class FakeDroneWS {
    constructor(url) {
      this.url = url; this.readyState = 0; window.__dws = this;
      if (!DZ.up) { setTimeout(() => { this.readyState = 3; if (this.onclose) this.onclose(); }, 30); return; }
      setTimeout(() => {
        this.readyState = 1; if (this.onopen) this.onopen();
        this._tell({ t: 'hello', version: '1.5.0', drones: DZ.drones.map(x => ({ name: x.name, spec: x.spec })), swarm: true, h264: '' });
        this.timer = setInterval(() => this._tell(dstate()), 200);
      }, 40);
    }
    _tell(o) { if (this.readyState === 1 && this.onmessage) this.onmessage({ data: JSON.stringify(o) }); }
    send(t) {
      const m = JSON.parse(t);
      m.t = performance.now();
      window.__dsent.push(m);
      const x = DZ.drones[m.drone || 0];
      let err = '', data = null;
      if (m.op === 'ping') { this._tell({ t: 'pong', id: m.id }); return; }
      if (m.op === 'command') {
        if (m.name === 'takeoff') { if (x.d.armed === 2) err = 'Already flying.'; else { x.d.armed = 2; x.d.alt = 2.1; } }
        else if (m.name === 'land') { if (!x.d.armed) err = 'The motors are not running.'; else { x.d.armed = 0; x.d.alt = 0; } }
        else if (m.name === 'rth' && x.d.armed !== 2) err = 'Return to home works in flight only.';
        else if (m.name === 'record') x.cam.rec = x.cam.rec ? 0 : 1;
      }
      if (m.op === 'mission') x.mission = { state: 'running', msg: 'All waypoints confirmed. Mission running.', total: m.points.length, acked: m.points.length };
      if (m.op === 'set' && m.key === 'flightLog') DZ.drones.forEach(z => { z.flightLog = m.value === '1' ? 1 : 0; });
      if (m.op === 'swarm') {
        if (m.cmd === 'dir') DZ.swarm.dir = m.arg;
        if (m.cmd === 'start') { DZ.swarm.moving = 1; DZ.swarm.status = { state: 'moving', msg: 'Both drones moving ' + DZ.swarm.dir + '.' }; }
        if (m.cmd === 'stop' || m.cmd === 'stopAll') { DZ.swarm.moving = 0; DZ.swarm.status = { state: 'idle', msg: 'Stopped: both drones hold where they are.' }; }
        if (m.cmd === 'takeoff') DZ.drones.forEach(z => { z.d.armed = 2; z.d.alt = 2; });
      }
      if (m.op === 'log') data = 'Connected to the remote.\nTake off: sent.\n';
      if (m.op === 'settings') data = { video: 1, flightLog: x.flightLog, rtsp: '', media: '', link: x.spec, version: 'fake' };
      if (m.id !== undefined) setTimeout(() => this._tell({ t: 'reply', id: m.id, op: m.op, error: err, data }), 20);
    }
    close() { this.readyState = 3; clearInterval(this.timer); }
  }
  class FakeWS {
    constructor(url) {
      if (/:9092\b/.test(url)) return new FakeDroneWS(url);
      this.url = url; this.readyState = 0; window.__ws = this;
      setTimeout(() => { this.readyState = 1; if (this.onopen) this.onopen(); }, 30);
    }
    send(t) {
      const m = JSON.parse(t);
      m.t = performance.now();
      window.__sent.push(m);
      if (m.op === 'subscribe') window.__subs[m.topic] = m;
      if (m.op === 'unsubscribe') delete window.__subs[m.topic];
      if (m.op === 'call_service') setTimeout(() => this.onmessage && this.onmessage({ data: JSON.stringify({ op: 'service_response', id: m.id, values: {}, result: true }) }), 30);
      if (m.op === 'publish' && m.topic === '/ugv/drive/driver' && S.drive.driver_lock) {
        const o = JSON.parse(m.msg.data), d = S.drive.driver;
        if (o.op === 'release') { if (d && d.id === o.id) { S.drive.driver = null; if (S.drive.mode === 'MANUAL') S.drive.mode = 'HOLD'; } }
        else if (!d || d.id === o.id) S.drive.driver = { id: o.id, name: o.name, age_s: 0, since_s: 0 };
      }
      const noDriver = S.drive.driver_lock && !S.drive.driver;      // the drive node: MANUAL only with a driver
      if (m.op === 'publish' && m.topic === '/ugv/drive/mode' && !S.drive.estop && !(m.msg.data === 'MANUAL' && noDriver))
        S.drive.mode = m.msg.data === 'RC' ? 'HOLD' : m.msg.data;
      if (m.op === 'publish' && m.topic === '/ugv/estop') { S.drive.estop = m.msg.data; if (m.msg.data) S.drive.mode = 'HOLD'; }
      if (m.op === 'publish' && m.topic === '/ugv/fcu/mag_cal_yaw') {
        const y = ((m.msg.data % 360) + 360) % 360;
        if (P.hcal !== 'old') S.mission.heading_cal = Object.assign({}, HC0, { state: 'checking', yaw: y, heading: S.mission.vehicle.heading });
        clearTimeout(window.__calT1); clearTimeout(window.__calT2);
        if (P.hcal === 'fail') window.__calT1 = setTimeout(() => Object.assign(S.mission.heading_cal, { state: 'failed', why: 'the V6X: GPS required for mag quick cal', fcu: 'GPS required for mag quick cal' }), 700);
        else {
          window.__calT1 = setTimeout(() => { S.mission.vehicle.heading = y + 0.4; }, 500);           // PX4 took it
          if (P.hcal !== 'old') window.__calT2 = setTimeout(() => Object.assign(S.mission.heading_cal, { state: 'ok', err: 0.4, heading: y + 0.4, age_s: 0 }), 1600);
        }
      }
      if (m.op === 'publish' && m.topic === '/ugv/mission/command') {
        const c = JSON.parse(m.msg.data);
        if (c.cmd === 'start' && ['READY', 'DONE', 'FAILED'].includes(S.mission.state)) {
          const hc = S.mission.heading_cal;
          if (hc && hc.required && hc.state !== 'ok') S.mission.message = 'refused: calibrate the heading first (AUTONOMOUS: Calibrate)';
          else { S.mission.state = 'RUNNING'; S.mission.message = 'mission running'; S.drive.mode = 'AUTO'; }
        }
        if (c.cmd === 'override' && ['RUNNING', 'STARTING'].includes(S.mission.state)) { S.mission.state = 'PAUSED'; S.mission.message = 'paused: the operator took over'; }
        if (c.cmd === 'pause' && S.mission.state === 'RUNNING') { S.mission.state = 'PAUSED'; if (S.drive.mode === 'AUTO') S.drive.mode = 'HOLD'; }
        if (c.cmd === 'resume' && S.mission.state === 'PAUSED') { S.mission.state = 'RUNNING'; S.mission.message = 'resumed'; S.drive.mode = 'AUTO'; }
      }
    }
    close() { this.readyState = 3; }
  }
  window.WebSocket = FakeWS;
  const push = (topic, msg) => window.__ws && window.__ws.readyState === 1 && window.__ws.onmessage &&
    window.__ws.onmessage({ data: JSON.stringify({ op: 'publish', topic, msg }) });
  window.__push = push;
  setInterval(() => {
    push('/ugv/drive/state', { data: JSON.stringify(S.drive) });
    push('/ugv/mission/status', { data: JSON.stringify(S.mission) });
  }, 100);
  // a picture on every camera topic subscribed, 5 a second
  setInterval(() => {
    if (!window.__jpeg) return;
    for (const t of Object.keys(window.__subs)) if (/compressed$/.test(t)) push(t, { format: 'jpeg', data: window.__jpeg[t.includes('rear') ? 1 : 0] });
  }, 200);
  window.fetch = () => Promise.reject(new Error('offline test'));
  window.__pubs = topic => window.__sent.filter(m => m.op === 'publish' && m.topic === topic).map(m => m.msg);
})();
