/* The operator's screen: camera behind everything, map top-left, joystick right.
 *
 * React through htm, so there is no build step — no node_modules, no bundler,
 * no `npm run` before you can see a change on the tablet. Edit, pull down to
 * reload. Every library is vendored next to this file, so the only thing the
 * tablet fetches from the internet is map tiles.
 *
 * It talks to rosbridge over the Tailscale mesh. That is the whole transport:
 * the tablet is on 4G, the vehicle is on Starlink behind CGNAT, and neither can
 * accept an inbound connection — the mesh is what makes them adjacent.
 */
const html = htm.bind(React.createElement);
const { useState, useEffect, useRef, useCallback } = React;

/* ── Contract with the vehicle ──────────────────────────────────────────────
 *
 * CMD_HZ is not a preference. The firmware brakes and latches its e-stop if a
 * command has not arrived in UGV_CMD_TIMEOUT_MS (300 ms), so anything below
 * ~4 Hz stops the vehicle by accident. 10 Hz leaves room for two lost packets,
 * which over a satellite link is a normal afternoon.
 *
 * The zeros matter as much as the motion: this publishes CONTINUOUSLY, even
 * with nobody touching the stick. Silence is not "hold still" to the firmware,
 * it is "the operator is gone" — and it is right about that.
 */
const CMD_HZ    = 10;

/* What the operator can be shown.
 *
 * Six combinations — three views across the cameras — and exactly ONE at a
 * time. `raw` comes straight off whichever camera is chosen. The other two come
 * from the segmentation engine, and there is only one of those: it segments a
 * single stream, so choosing a camera while `seg` or `drive` is up REPOINTS the
 * engine rather than starting a second one.
 *
 * That is a real constraint, not a simplification. A second engine would be a
 * second 6.5 ms of GPU per frame and a second JPEG encode, for a view nobody is
 * looking at while they look at the first. */
const VIEWS = [
  { id: 'raw',  label: 'raw',   seg: false,
    topic: (n) => `/ugv/cam/index_${n}/image_raw/compressed` },
  { id: 'seg',  label: 'seg',   seg: true,
    topic: ()  => '/ugv/segmentation/overlay/compressed' },
  { id: 'drive',label: 'drive', seg: true,
    topic: ()  => '/ugv/segmentation/drivable/compressed' },
];

const CAMERAS = ['0', '1', '2', '4'];
const MAX_V     = 1.2;   // m/s at full deflection — deliberately not the 5.0 the firmware allows
const MAX_W     = 0.9;   // rad/s

const store = {
  get(k, d) { try { return localStorage.getItem(k) ?? d; } catch { return d; } },
  set(k, v) { try { localStorage.setItem(k, v); } catch {} },
};

/* ── Connection ─────────────────────────────────────────────────────────────*/
function useRos(url, wanted) {
  const [state, setState] = useState('idle');   // idle | connecting | live | lost
  const [error, setError] = useState('');
  const ref = useRef(null);

  useEffect(() => {
    if (!wanted || !url) return;
    let dead = false, retry = null;

    const open = () => {
      if (dead) return;
      setState('connecting');
      const ros = new ROSLIB.Ros({ url });
      ref.current = ros;
      ros.on('connection', () => { if (!dead) { setError(''); setState('live'); } });
      ros.on('error',      () => { /* 'close' always follows; report there */ });
      ros.on('close',      () => {
        if (dead) return;
        setState('lost');
        // Reconnect on our own. A satellite handover drops the socket for a few
        // hundred ms and the operator should never have to think about it.
        retry = setTimeout(open, 1500);
      });
    };
    open();
    return () => { dead = true; clearTimeout(retry); try { ref.current?.close(); } catch {} };
  }, [url, wanted]);

  return { ros: ref, state, error, setError };
}

/* ── Camera ─────────────────────────────────────────────────────────────────*/
//
// The transport is TCP, and that is the whole problem being solved here.
//
// rosbridge drops correctly at the ROS boundary: queue_length: 1 gives it a
// deque(maxlen=1), so a frame waiting there is replaced by the next one. But
// websocket_handler.send_message then does, once per message and with no bound,
//
//     asyncio.run_coroutine_threadsafe(self.prewrite_message(...), loop)
//
// When the uplink slows, write_message awaits and every frame after it becomes
// another pending coroutine. From that point nothing is dropped — TCP delivers
// all of them, in order, late — and the operator steers by where the vehicle
// WAS. Losing frames is fine; showing old ones is not.
//
// UDP would fix it at the root, and for browser video that means WebRTC: a
// signalling server, a media pipeline and a build step, against a console whose
// entire virtue is three static files served by python -m http.server. So the
// flow is controlled from this end, which is also the end that can see the
// damage:
//
//   1. measure the queueing delay
//   2. ask for fewer frames when it grows — rosbridge then drops them at the
//      deque, BEFORE the socket, which is the one place dropping is free
//   3. refuse to draw a frame that is too old
//   4. resubscribe when it is past what throttling can recover
//
// MEASURING THE DELAY WITHOUT A SHARED CLOCK. A tablet's clock and the
// vehicle's disagree by an unknown offset, so `now - stamp` is not a latency —
// it is a latency plus that offset. The offset is constant over a drive and
// queueing is not, so: track the SMALLEST `arrival - stamp` seen, treat it as
// the offset, and the excess over it is the queue. No NTP, no sync, correct
// from the second frame. The slow upward leak covers a stepped clock on the
// vehicle; a clock that jumps the other way is picked up at once by the min.
const STALE_HIDE = 0.60;   // s queued: stop drawing — the picture is a lie
const BACK_OFF   = 0.35;   // s queued: ask for fewer frames
const RECOVER    = 0.15;   // s queued: it is keeping up, ask for more
const FLUSH_AT   = 1.20;   // s queued: resubscribe, to dump what is already sent

function useCamera(rosRef, live, topic) {
  const [src, setSrc]   = useState(null);
  const [fps, setFps]   = useState(0);
  const [lag, setLag]   = useState(0);
  const [rate, setRate] = useState(0);      // throttle_rate, ms. 0 = every frame
  const [flush, setFlush] = useState(0);
  const seen  = useRef([]);
  const base  = useRef(Infinity);
  const lastChange = useRef(0);
  const lastFlush  = useRef(0);
  const lastPush   = useRef(0);

  useEffect(() => {
    if (!live || !rosRef.current || !topic) return;
    // One Topic per rate, and the previous one unsubscribed first (the cleanup
    // below runs before this effect re-runs). rosbridge merges a client's
    // subscriptions to a topic by taking the SMALLEST throttle_rate, so leaving
    // the old registration in place would make every new rate a no-op.
    const sub = new ROSLIB.Topic({
      ros: rosRef.current, name: topic,
      messageType: 'sensor_msgs/CompressedImage',
      throttle_rate: rate, queue_length: 1, compression: 'none',
    });

    sub.subscribe((m) => {
      const nowS = Date.now() / 1000;
      const st = m.header && m.header.stamp;
      // ROS 2 spells it nanosec. Older bridges say nsec; accept both rather
      // than silently reading undefined and calling the lag zero.
      const stamp = st ? st.sec + (st.nanosec != null ? st.nanosec : (st.nsec || 0)) * 1e-9 : null;

      let excess = 0;
      if (stamp) {
        const off = nowS - stamp;
        if (off < base.current) base.current = off;
        else base.current += 0.001;          // leak ~1 ms/frame, for a clock step
        excess = off - base.current;
      }

      const now = Date.now();
      // Pushed to React at 5 Hz, not per frame: this is a number a human reads,
      // and re-rendering the whole console 25 times a second to move it costs
      // battery on the device that can least afford it.
      if (now - lastPush.current > 200) { lastPush.current = now; setLag(excess); }

      // 3. A stale frame is not drawn at all. Leaving the last good one on
      //    screen would be worse than a blank: it still looks live.
      if (excess < STALE_HIDE) {
        setSrc('data:image/jpeg;base64,' + m.data);
        const t = performance.now();
        seen.current = seen.current.filter((x) => t - x < 1000);
        seen.current.push(t);
        setFps(seen.current.length);
      } else {
        setFps(0);
      }

      // 4. Past what throttling can undo: the backlog is already in the socket,
      //    and only dropping the subscription clears it.
      if (excess > FLUSH_AT && now - lastFlush.current > 4000) {
        lastFlush.current = now;
        lastChange.current = now;
        base.current = Infinity;
        setFlush((n) => n + 1);
        return;
      }

      // 2. AIMD: back off by doubling, recover in steps. The same shape
      //    congestion control has had for forty years, for the same reason —
      //    overshoot is cheap to cause and expensive to drain.
      //
      //    One second between changes, not two. Measured against a deliberately
      //    slow reader: at two seconds the first correction landed at t=6 s with
      //    3.25 s already queued, which is a long way for a moving vehicle to
      //    travel behind its own picture. Each change costs an unsubscribe and a
      //    resubscribe, so this is not free — see the re-measurement in the
      //    commit that set it.
      if (now - lastChange.current > 1000) {
        if (excess > BACK_OFF) {
          lastChange.current = now;
          setRate((r) => Math.min(r === 0 ? 100 : r * 2, 1000));
        } else if (excess < RECOVER && rate > 0) {
          lastChange.current = now;
          setRate((r) => (r <= 100 ? 0 : r - 100));
        }
      }
    });

    return () => { try { sub.unsubscribe(); } catch {} };
  }, [live, topic, rate, flush, rosRef.current]);

  return { src, fps, lag, rate };
}

/* ── Position ───────────────────────────────────────────────────────────────*/
function useFix(rosRef, live) {
  const [fix, setFix] = useState(null);

  useEffect(() => {
    if (!live || !rosRef.current) return;

    // Both sources, not one. /gps/filtered only exists while ekf_gps_imu.sh is
    // running; /ugv/gnss/fix is the receiver's own position and is there
    // whenever the board is. Subscribing to the filtered topic alone means an
    // operator driving without the EKF sees no coordinates at all, which reads
    // as a broken GPS rather than as a filter that was never started.
    //
    // Filtered wins when it is arriving. `at` is what decides that: a fix is
    // only overwritten by a lower-priority source once the better one has gone
    // quiet for two seconds.
    const seen = { filtered: 0, raw: 0 };

    const take = (src, prio) => (m) => {
      const now = Date.now();
      seen[src] = now;
      if (!Number.isFinite(m.latitude) || !Number.isFinite(m.longitude)) return;
      if (m.latitude === 0 && m.longitude === 0) return;
      if (prio === 1 && now - seen.filtered < 2000) return;   // filtered still live
      setFix({
        lat: m.latitude, lon: m.longitude,
        acc: Math.sqrt(Math.max(0, m.position_covariance?.[0] ?? 0)),
        src: prio === 0 ? 'ekf' : 'gnss',
      });
    };

    const subs = [
      ['/gps/filtered', 'filtered', 0],
      ['/ugv/gnss/fix', 'raw', 1],
    ].map(([name, key, prio]) => {
      const t = new ROSLIB.Topic({
        ros: rosRef.current, name,
        messageType: 'sensor_msgs/NavSatFix', throttle_rate: 500, queue_length: 1,
      });
      t.subscribe(take(key, prio));
      return t;
    });

    return () => subs.forEach((t) => { try { t.unsubscribe(); } catch {} });
  }, [live, rosRef.current]);

  return fix;
}

/* ── Vehicle health, straight from the MCU ──────────────────────────────────*/
function useMcu(rosRef, live) {
  const [mcu, setMcu] = useState({ estop: null, src: '', seen: false });
  useEffect(() => {
    if (!live || !rosRef.current) return;
    const sub = new ROSLIB.Topic({
      ros: rosRef.current, name: '/diagnostics',
      messageType: 'diagnostic_msgs/DiagnosticArray', throttle_rate: 500,
    });
    sub.subscribe((m) => {
      // hardware_id is how the board identifies itself; everything else on
      // /diagnostics belongs to some ROS node and is not the vehicle's state.
      const st = (m.status || []).find((s) => s.hardware_id === 'ugv_mcu');
      if (!st) return;
      const kv = Object.fromEntries((st.values || []).map((v) => [v.key, v.value]));
      setMcu({ estop: kv.estop === 'true' || kv.estop === '1',
               src: kv.estop_src || '', seen: true });
    });
    return () => { try { sub.unsubscribe(); } catch {} };
  }, [live, rosRef.current]);
  return mcu;
}

/* ── The command stream ─────────────────────────────────────────────────────*/
function useDriver(rosRef, live) {
  const axes = useRef({ v: 0, w: 0 });
  const pubRef = useRef(null);

  useEffect(() => {
    if (!live || !rosRef.current) return;
    const cmd = new ROSLIB.Topic({
      ros: rosRef.current, name: '/cmd_vel',
      messageType: 'geometry_msgs/Twist',
    });
    pubRef.current = cmd;
    const id = setInterval(() => {
      const { v, w } = axes.current;
      cmd.publish(new ROSLIB.Message({
        linear:  { x: v, y: 0, z: 0 },
        angular: { x: 0, y: 0, z: w },
      }));
    }, 1000 / CMD_HZ);
    return () => {
      clearInterval(id);
      // Leave it stopped, explicitly. Relying on the watchdog to notice would
      // work, but it would also latch the e-stop on every disconnect.
      try { cmd.publish(new ROSLIB.Message({ linear:{x:0,y:0,z:0}, angular:{x:0,y:0,z:0} })); } catch {}
    };
  }, [live, rosRef.current]);

  const drive = useCallback((v, w) => { axes.current = { v, w }; }, []);
  return drive;
}

/* ── Joystick ───────────────────────────────────────────────────────────────*/
function Stick({ onDrive, disabled }) {
  const box = useRef(null);
  const [held, setHeld] = useState(false);
  const [xy, setXy] = useState({ x: 0, y: 0 });
  const touchId = useRef(null);

  // Its own touch identifier, so a second finger elsewhere on the screen — the
  // e-stop, the map — does not drag the stick with it.
  const at = (e) => {
    const t = [...(e.touches || [])].find((t) => t.identifier === touchId.current)
           || (e.touches ? null : e);
    if (!t) return null;
    const r = box.current.getBoundingClientRect();
    const R = r.width / 2;
    let dx = (t.clientX - (r.left + R)) / R;
    let dy = (t.clientY - (r.top  + R)) / R;
    const m = Math.hypot(dx, dy);
    if (m > 1) { dx /= m; dy /= m; }
    return { x: dx, y: dy };
  };

  const move = (e) => {
    if (disabled) return;
    const p = at(e); if (!p) return;
    e.preventDefault();
    setXy(p);
    // Up on the screen is forward, so the sign flips. Deadzone is 12%: a thumb
    // resting on a moving vehicle is not a command.
    const dz = (n) => (Math.abs(n) < 0.12 ? 0 : n);
    onDrive(dz(-p.y) * MAX_V, dz(-p.x) * MAX_W);
  };

  const release = () => {
    touchId.current = null; setHeld(false); setXy({ x: 0, y: 0 }); onDrive(0, 0);
  };

  const start = (e) => {
    if (disabled) return;
    const t = e.touches?.[0];
    touchId.current = t ? t.identifier : null;
    setHeld(true); move(e);
  };

  const R = 58;
  return html`
    <div className=${'stick' + (held ? ' held' : '')} ref=${box}
         onTouchStart=${start} onTouchMove=${move}
         onTouchEnd=${release} onTouchCancel=${release}
         onMouseDown=${start}
         onMouseMove=${(e) => held && move(e)}
         onMouseUp=${release} onMouseLeave=${() => held && release()}>
      <svg className="cross" viewBox="0 0 100 100">
        <line x1="50" y1="8" x2="50" y2="92" stroke="#fff" strokeWidth="1"/>
        <line x1="8" y1="50" x2="92" y2="50" stroke="#fff" strokeWidth="1"/>
      </svg>
      <div className="knob" style=${{ transform: `translate(${xy.x * R}px, ${xy.y * R}px)` }}></div>
    </div>`;
}

/* ── Map panel ──────────────────────────────────────────────────────────────────*/
function MapPanel({ fix, big, onToggle }) {
  const el = useRef(null), map = useRef(null), me = useRef(null);
  const followed = useRef(false);

  useEffect(() => {
    if (map.current) return;
    map.current = L.map(el.current, {
      zoomControl: false, attributionControl: false, dragging: true,
    }).setView([-6.9350, 107.6505], 17);
    // Tiles come from the tablet's own 4G, NOT through the vehicle. Routing them
    // over Starlink would spend the uplink the video needs on map squares.
    L.tileLayer('https://tile.openstreetmap.org/{z}/{x}/{y}.png', { maxZoom: 19 })
      .addTo(map.current);
    me.current = L.marker([-6.9350, 107.6505], {
      icon: L.divIcon({ className: '', html: '<div class="me"></div>', iconSize: [16, 16] }),
    }).addTo(map.current);
  }, []);

  useEffect(() => { map.current?.invalidateSize(); }, [big]);

  useEffect(() => {
    if (!fix || !map.current) return;
    me.current.setLatLng([fix.lat, fix.lon]);
    // Recentre only on the first fix, then follow. Fighting the operator's pan
    // every half second makes the map unusable.
    if (!followed.current) { map.current.setView([fix.lat, fix.lon], 18); followed.current = true; }
    else map.current.panTo([fix.lat, fix.lon], { animate: true, duration: .4 });
  }, [fix]);

  return html`
    <div className=${'map-wrap' + (big ? ' big' : '')}>
      <div id="map" ref=${el}></div>
      <button className="map-toggle" onClick=${onToggle}>${big ? '⤡' : '⤢'}</button>
    </div>`;
}

/* ── Screen ─────────────────────────────────────────────────────────────────*/
function App() {
  // ?host=100.x&cam=2 skips the sheet entirely, so the tablet's home-screen
  // icon opens straight onto the vehicle. Typing an IP address on a touch
  // keyboard while standing next to a running machine is not a good moment.
  const q = new URLSearchParams(location.search);
  const [host,  setHost]  = useState(q.get('host') || store.get('ugv.host', ''));
  const [cam,   setCam]   = useState(q.get('cam')  || store.get('ugv.cam', '2'));
  const [go,    setGo]    = useState(Boolean(q.get('host')));
  const [big,   setBig]   = useState(false);
  const [view,  setView]  = useState(q.get('view') || store.get('ugv.view', 'raw'));

  const url = host ? `ws://${host}:9090` : '';
  const { ros, state } = useRos(url, go);
  const live = state === 'live';

  const chosen = VIEWS.find((v) => v.id === view) || VIEWS[0];
  const topic  = chosen.topic(cam);

  // There is one engine. Pointing it is how seg and drive follow the camera —
  // input_topic is a runtime parameter on segmentation_node for exactly this,
  // and restarting the node instead would drop the costmap layer with it.
  const aim = useCallback((n) => {
    if (!ros.current) return;
    new ROSLIB.Service({
      ros: ros.current,
      name: '/segmentation_node/set_parameters',
      serviceType: 'rcl_interfaces/srv/SetParameters',
    }).callService(new ROSLIB.ServiceRequest({
      parameters: [{
        name: 'input_topic',
        // 4 is rcl_interfaces ParameterType.PARAMETER_STRING. Sending the wrong
        // type is accepted and then ignored, which looks like the camera simply
        // refusing to change.
        value: { type: 4, string_value: `/ugv/cam/index_${n}/image_raw` },
      }],
    }), () => {}, () => {});
  }, []);

  // Aim on arrival too, not only on a tap. Opening straight onto a seg view —
  // which a home-screen icon with ?view=drive does, and which is the normal way
  // an operator starts — left the engine wherever it happened to be pointed,
  // and the console showed an empty frame for a camera it had never asked for.
  useEffect(() => {
    if (live && chosen.seg) aim(cam);
  }, [live, chosen.seg, cam, aim]);

  const pick = (id) => {
    setView(id); store.set('ugv.view', id);
    if (VIEWS.find((v) => v.id === id)?.seg) aim(cam);
  };
  const setCamera = (n) => {
    setCam(n); store.set('ugv.cam', n);
    if (chosen.seg) aim(n);
  };
  const { src, fps, lag, rate } = useCamera(ros, live, topic);
  const fix   = useFix(ros, live);
  const mcu   = useMcu(ros, live);
  const drive = useDriver(ros, live);

  const estop = (asserted) => {
    if (!ros.current) return;
    new ROSLIB.Topic({ ros: ros.current, name: '/ugv/estop', messageType: 'std_msgs/Bool' })
      .publish(new ROSLIB.Message({ data: asserted }));
  };

  const connect = (e) => {
    e.preventDefault();
    store.set('ugv.host', host); store.set('ugv.cam', cam);
    setGo(true);
    document.documentElement.requestFullscreen?.().catch(() => {});
  };

  if (!go) return html`
    <form className="sheet" onSubmit=${connect}>
      <h1>UGV</h1>
      <p>The vehicle's Tailscale address. Both devices must be signed in to the
         same Tailscale account, and the app on this tablet must be running.</p>
      <input value=${host} onInput=${(e) => setHost(e.target.value.trim())}
             placeholder="100.109.62.4" inputmode="decimal" autofocus />
      <input value=${cam} onInput=${(e) => setCam(e.target.value.replace(/\D/g, ''))}
             placeholder="camera index — 2" inputmode="numeric" />
      <button type="submit">Connect</button>
    </form>`;

  const latched = mcu.seen && mcu.estop;
  const dot = live ? 'var(--live)' : state === 'connecting' ? 'var(--warn)' : 'var(--stop)';

  return html`
    <div>
      <div className="rotate">
        <svg width="52" height="52" viewBox="0 0 24 24" fill="none"
             stroke="currentColor" strokeWidth="1.5">
          <rect x="3" y="7" width="18" height="10" rx="2"/>
          <path d="M7 3.5a9 9 0 0 1 10 0"/>
        </svg>
        <div>Turn the device sideways</div>
        <div style=${{ fontSize: 12 }}>the console needs the long edge</div>
      </div>
      ${src
        ? html`<img className="feed" src=${src} alt="" />`
        : html`<div className="feed-none">
                 ${!live
                   ? html`<div>
                       <div>can't reach ${host}</div>
                       <div style=${{ fontSize: 12, marginTop: 8, lineHeight: 1.7 }}>
                         open Tailscale on this device and check it is connected<br/>
                         then, on the vehicle: ./scripts/run/tablet_teleop.sh
                       </div>
                     </div>`
                   : html`<div>
                       <div>nothing is publishing ${topic}</div>
                       <div style=${{ fontSize: 12, marginTop: 8 }}>
                         ${chosen.seg
                           ? `segmentation is not running, or not yet pointed at camera ${cam}`
                           : `on the vehicle: camera_segmentation.sh --devices ${cam}`}
                       </div>
                     </div>`}
               </div>`}

      <div className="picker">
        ${VIEWS.map((v) => html`
          <button key=${v.id}
                  className=${'chip' + (v.id === view ? ' on' : '')}
                  onClick=${() => pick(v.id)}>${v.label}</button>`)}
        <span className="sep"></span>
        ${CAMERAS.map((n) => html`
          <button key=${n}
                  className=${'chip' + (n === cam ? ' on' : '')}
                  onClick=${() => setCamera(n)}>${n}</button>`)}
      </div>

      <${MapPanel} fix=${fix} big=${big} onToggle=${() => setBig(!big)} />

      <div className="hud">
        <div className="row"><span className="k">
          <span className="dot" style=${{ background: dot }}></span>link</span>
          <b>${live ? 'up' : state}</b></div>
        <div className="row"><span className="k">video</span>
            <b>${fps} fps${rate ? ` · ${1000 / rate | 0}/s cap` : ''}${
              lag > 0.15 ? ` · +${lag.toFixed(1)}s` : ''}</b></div>
        <div className="row"><span className="k">fix</span>
          <b>${fix ? `${fix.src} ±${fix.acc.toFixed(1)} m` : 'no gps'}</b></div>
        ${fix && html`<div className="row"><span className="k">lat</span>
          <b>${fix.lat.toFixed(6)}</b></div>
        <div className="row"><span className="k">lon</span>
          <b>${fix.lon.toFixed(6)}</b></div>`}
        <div className="row"><span className="k">mcu</span>
          <b style=${{ color: latched ? 'var(--warn)' : 'var(--ink)' }}>
            ${!mcu.seen ? '—' : latched ? 'stopped' : 'armed'}</b></div>
      </div>

      <button className=${'estop' + (latched ? ' latched' : '')}
              onClick=${() => estop(!latched)}>
        ${latched ? 'RE-ARM' : 'STOP'}
      </button>
      ${latched && mcu.src &&
        html`<div className="estop-why">latched: ${mcu.src}</div>`}

      <${Stick} onDrive=${drive} disabled=${!live || latched} />
    </div>`;
}

ReactDOM.createRoot(document.getElementById('root')).render(html`<${App} />`);
