"""The console (web/) in headless Chrome, on a fake vehicle: no network, nothing reaches a live rosbridge.

    python3 ugv/tools/gcs/test/run_tests.py                       every screen size, every scenario
    python3 ugv/tools/gcs/test/run_tests.py phone tablet          some sizes (redmi phone smallphone phone800 pixel5 tablet
                                                                  desk1280 desk1366 desk1920)
    python3 ugv/tools/gcs/test/run_tests.py phone:multitouch      one scenario at one size (shots multitouch sticks
                                                                  horn override rear drone dronefly settings remote)
    python3 ugv/tools/gcs/test/probe_map_keys.py                  the map's own touch, the arrow keys, a mouse

Real touches (CDP Input.dispatchTouchEvent: the browser's own gesture handling, so a second finger's tap makes no
click, as on a phone), the fake vehicle in fake.js (it answers mode requests and mission commands as the DGX would),
and the layout checked for overlaps at each size. Screenshots in --out (default /tmp/ugv_gcs_test). Needs
google-chrome. Made 2026-12-15 for multitouch, the rear window, the horn and the override.
"""
import argparse
import base64
import json
import os
import sys
import time

sys.path.insert(0, os.path.dirname(__file__))
from cdp import Chrome  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
_ap = argparse.ArgumentParser()
_ap.add_argument('want', nargs='*')
_ap.add_argument('--web', default=os.path.join(HERE, '..', 'web'))
_ap.add_argument('--out', default='/tmp/ugv_gcs_test')
_args, _ = _ap.parse_known_args()
WEB, OUT, WANT = _args.web, _args.out, set(_args.want)
os.makedirs(OUT, exist_ok=True)
FAKE = open(os.path.join(HERE, 'fake.js')).read()
_SPLASH = os.path.join(HERE, '..', '..', 'android', 'android', 'app', 'src', 'main', 'res', '{}', 'splash.png')
IMG = [base64.b64encode(open(os.environ.get(k) or _SPLASH.format(d), 'rb').read()).decode()   # any picture will do
       for k, d in (('IMG_FRONT', 'drawable-land-mdpi'), ('IMG_REAR', 'drawable-port-mdpi'))]
RESULTS = []


def check(name, ok, info=''):
    RESULTS.append((name, bool(ok), info))
    print(('PASS ' if ok else 'FAIL ') + name + (f'  [{info}]' if info else ''), flush=True)


def page(w, h, preset, touch=True, mobile=False):
    c = Chrome(w, h, touch=touch, mobile=mobile)
    c.s('Network.enable')
    c.s('Network.setBlockedURLs', urls=['*arcgisonline*', '*openstreetmap*'])
    c.goto('file://' + os.path.abspath(WEB) + '/index.html',
           init_js=f'window.__PRESET = {json.dumps(preset)};\n' + FAKE)
    c.js(f'window.__jpeg = {json.dumps(IMG)}')
    time.sleep(1.0)
    return c


def rect(c, sel):
    r = c.js(f"(() => {{ const e = document.querySelector({json.dumps(sel)}); if (!e) return null; const b = e.getBoundingClientRect();"
             f" return [b.left, b.top, b.width, b.height, getComputedStyle(e).display]; }})()")
    return r


def center(c, sel):
    r = rect(c, sel)
    return r[0] + r[2] / 2, r[1] + r[3] / 2


def drive(c, **kw):
    c.js(f'Object.assign(window.__state.drive, {json.dumps(kw)})')


def mission(c, **kw):
    c.js(f'Object.assign(window.__state.mission, {json.dumps(kw)})')


def pubs(c, topic):
    return c.js(f'window.__pubs({json.dumps(topic)})')


GAP = 2   # px: two controls closer than this count as touching (fonts on a phone run a little larger than here)


def overlaps(c, sels):
    """Pairs of visible elements whose boxes overlap."""
    boxes = {}
    for s in sels:
        r = rect(c, s)
        if r and r[4] != 'none' and r[2] > 0 and r[3] > 0:
            boxes[s] = r
    bad = []
    ks = list(boxes)
    for i in range(len(ks)):
        for j in range(i + 1, len(ks)):
            a, b = boxes[ks[i]], boxes[ks[j]]
            if {ks[i], ks[j]} == {'#flytools', '#camtools'}:   # side by side by design: the column's buttons are narrower than it
                continue
            if a[0] < b[0] + b[2] + GAP and b[0] < a[0] + a[2] + GAP and a[1] < b[1] + b[3] + GAP and b[1] < a[1] + a[3] + GAP:
                bad.append(f'{ks[i]} x {ks[j]}')
    return bad


LAYOUT = ['#stick-l', '#stick-r', '#gear', '#horn-l', '#horn-r', '#stick-l .shead', '#stick-r .shead', '#gear .shead', '#pip', '#pip2', '.tgroup:first-child', '#bottom .tgroup:last-child',
          '#plan', '#flytools', '#plan-tab', '#override', '#maptools', '#zoompad', '#toolbar', '#camtools']

PROGRESS = dict(total_m=820, remaining_m=515, road_m=700, offroad_m=120, wp_next=4, wp_total=14, segment_kind='road')


def scenario_multitouch(tag, w, h):
    """A thumb holds the throttle; another finger taps the gear, a camera button, the E-STOP. (CDP cannot lift one
    finger while another stays down: both come up together, which is still a two-finger sequence: no native click.)"""
    c = page(w, h, {'mode': 'teleop'})
    drive(c, mode='MANUAL')
    time.sleep(0.4)
    sx, sy = center(c, '#stick-l')

    def hold_and_tap(sel, fid):
        c.touch('touchStart', [(0, sx, sy)])
        c.touch('touchMove', [(0, sx, sy - 25)])
        c.touch('touchMove', [(0, sx, sy - 45)])
        time.sleep(0.15)
        bx, by = center(c, sel)
        c.touch('touchStart', [(0, sx, sy - 45), (fid, bx, by)])
        time.sleep(0.1)
        c.touch('touchEnd', [])
        time.sleep(0.3)

    hold_and_tap('#gear button[data-g=R]', 1)
    g = c.js("document.querySelector('#gear').dataset.g")
    check(f'{tag}: gear tapped while a stick is held', g == 'R', g)
    st = pubs(c, '/ugv/drive/sticks')
    last = json.loads(st[-1]['data']) if st else {}
    check(f'{tag}: sticks go out with the new gear', last.get('gear') == 'R', json.dumps(last))
    hold_and_tap('#camtools button[data-v=rear]', 2)
    cam = c.js("document.querySelector('#camtools button[data-v=rear]').classList.contains('active')")
    check(f'{tag}: a button tapped while a stick is held', cam)
    n = len(c.js("window.__sent.filter(m => m.op === 'subscribe' && m.topic === '/ugv/cam/rear/image_raw/compressed')"))
    hold_and_tap('#camtools button[data-v=zoom]', 3)
    time.sleep(0.3)
    zoom = c.js("document.querySelector('#camtools button[data-v=zoom]').classList.contains('active')")
    check(f'{tag}: one tap = one click (no double from the browser)', zoom and c.js("JSON.parse(localStorage.getItem('ugv.cam'))") == 'zoom')
    hold_and_tap('#btn-estop', 4)
    es = c.js("document.querySelector('#btn-estop').classList.contains('on')")
    confirm = c.js("document.querySelector('#confirm').classList.contains('show')")
    check(f'{tag}: E-STOP tapped while a stick is held (on, not straight to its release)', es and not confirm, f'on={es} confirm={confirm}')
    c.close()


def scenario_two_sticks(tag, w, h):
    c = page(w, h, {'mode': 'teleop'})
    drive(c, mode='MANUAL')
    time.sleep(0.3)
    gx, gy = center(c, '#gear button[data-g=D]')
    c.touch('touchStart', [(9, gx, gy)])
    c.touch('touchEnd', [])
    time.sleep(0.2)
    lx, ly = center(c, '#stick-l')
    rx, ry = center(c, '#stick-r')
    c.touch('touchStart', [(0, lx, ly)])
    c.touch('touchStart', [(0, lx, ly), (1, rx, ry)])
    for k in range(1, 6):
        c.touch('touchMove', [(0, lx, ly - 10 * k), (1, rx + 10 * k, ry)])
    time.sleep(0.4)
    last = json.loads(pubs(c, '/ugv/drive/sticks')[-1]['data'])
    check(f'{tag}: both sticks at once', last['gear'] == 'D' and last['thr'] > 10 and last['steer'] > 20, json.dumps(last))
    c.touch('touchEnd', [])
    time.sleep(0.3)
    last = json.loads(pubs(c, '/ugv/drive/sticks')[-1]['data'])
    check(f'{tag}: both released = zeros', last['thr'] == 0 and last['steer'] == 0, json.dumps(last))
    c.close()


def scenario_horn(tag, w, h):
    """Two red circles, one by each stick: the horn sounds only while both are held (or H)."""
    c = page(w, h, {'mode': 'teleop'})
    drive(c, mode='MANUAL')
    time.sleep(0.3)
    lx, ly = center(c, '#horn-l')
    rx, ry = center(c, '#horn-r')
    for name, (x, y) in (('left', (lx, ly)), ('right', (rx, ry))):
        c.touch('touchStart', [(0, x, y)])
        time.sleep(0.5)
        other = '#horn-r' if name == 'left' else '#horn-l'
        check(f'{tag}: the {name} circle alone = silent, the other pulses', not pubs(c, '/ugv/horn')
              and c.js(f"document.querySelector('{other}').classList.contains('want')"), str(pubs(c, '/ugv/horn')))
        c.touch('touchEnd', [])
        time.sleep(0.2)
    check(f'{tag}: still silent after one circle at a time', not pubs(c, '/ugv/horn'))
    c.touch('touchStart', [(0, lx, ly)])
    c.touch('touchStart', [(0, lx, ly), (1, rx, ry)])
    time.sleep(0.7)
    on = pubs(c, '/ugv/horn')
    check(f'{tag}: both circles held = sounding, repeated', len(on) >= 3 and all(m['data'] for m in on)
          and c.js("[...document.querySelectorAll('.horn')].every(b => b.classList.contains('on'))"), f'{len(on)} msgs')
    c.touch('touchEnd', [])
    time.sleep(0.3)
    hs = pubs(c, '/ugv/horn')
    check(f'{tag}: released = false, once', hs[-1]['data'] is False and sum(1 for m in hs if m['data'] is False) == 1, f'{len(hs)}')
    time.sleep(0.4)
    check(f'{tag}: quiet after the release', len(pubs(c, '/ugv/horn')) == len(hs)
          and not c.js("document.querySelector('.horn.on, .horn.held, .horn.want')"))
    n = len(hs)
    c.js("window.dispatchEvent(new KeyboardEvent('keydown', {code: 'KeyH'}))")
    time.sleep(0.5)
    c.js("window.dispatchEvent(new KeyboardEvent('keyup', {code: 'KeyH'}))")
    time.sleep(0.2)
    hk = pubs(c, '/ugv/horn')[n:]
    check(f'{tag}: H alone sounds it', len(hk) >= 3 and hk[0]['data'] and hk[-1]['data'] is False, f'{len(hk)}')
    c.close()


def scenario_override(tag, w, h, panel='open'):
    c = page(w, h, {'mode': 'auto', 'panel': panel})
    drive(c, mode='AUTO', sent={'gear': 'D', 'thr': 30, 'steer': 0, 'speed': 0, 'rotate': 0})
    c.js("window.__state.drive.teensy.gear = 'D'")
    mission(c, state='RUNNING', message='following the road: 515 m to go', progress=PROGRESS)
    time.sleep(0.6)
    c.shot(f'{OUT}/{tag}_auto_{panel}.png')
    bad = overlaps(c, LAYOUT)
    check(f'{tag}: autonomous ({panel}) layout without overlaps', not bad, '; '.join(bad))
    g = c.js("document.querySelector('#gear').dataset.g")
    check(f'{tag}: the console gear follows the vehicle (D)', g == 'D', g)
    # a bare touch: nothing
    lx, ly = center(c, '#stick-l')
    c.touch('touchStart', [(0, lx, ly)])
    c.touch('touchMove', [(0, lx, ly - 3)])
    time.sleep(0.3)
    check(f'{tag}: a bare touch does not take over', not pubs(c, '/ugv/drive/mode') and not c.js("document.querySelector('#app').classList.contains('overriding')"))
    # moved: takes over
    for k in range(1, 6):
        c.touch('touchMove', [(0, lx, ly - 10 * k)])
    time.sleep(0.5)
    modes = [m['data'] for m in pubs(c, '/ugv/drive/mode')]
    cmds = [json.loads(m['data'])['cmd'] for m in pubs(c, '/ugv/mission/command')]
    evs = [json.loads(m['data']) for m in pubs(c, '/ugv/override/event')]
    check(f'{tag}: stick moved = MANUAL', modes == ['MANUAL'], str(modes))
    check(f'{tag}: the mission told "override" (no pause/HOLD)', cmds == ['override'], str(cmds))
    check(f'{tag}: override start event', len(evs) == 1 and evs[0]['event'] == 'start' and evs[0]['trigger'] == 'stick', json.dumps(evs)[:200])
    st = pubs(c, '/ugv/drive/sticks')
    last = json.loads(st[-1]['data']) if st else {}
    check(f'{tag}: the sticks drive, in D', last.get('gear') == 'D' and last.get('thr', 0) > 10, json.dumps(last))
    check(f'{tag}: the camera big', c.js("document.querySelector('#app').classList.contains('main-video')"))
    time.sleep(0.4)
    c.shot(f'{OUT}/{tag}_override_{panel}.png')
    bad = overlaps(c, LAYOUT)
    check(f'{tag}: override ({panel}) layout without overlaps', not bad, '; '.join(bad))
    c.touch('touchEnd', [])
    time.sleep(0.3)
    # resume: the confirm asks why
    rx, ry = center(c, '#ov-resume')
    c.touch('touchStart', [(5, rx, ry)])
    c.touch('touchEnd', [])
    time.sleep(0.4)
    check(f'{tag}: resume asks (slide) with WHY', c.js("document.querySelector('#confirm').classList.contains('show') && !document.querySelector('#ov-why').hidden"))
    c.shot(f'{OUT}/{tag}_resume_{panel}.png')
    wx, wy = center(c, '#ov-why button[data-r=wrong_path]')
    c.touch('touchStart', [(6, wx, wy)])
    c.touch('touchEnd', [])
    time.sleep(0.2)
    kx, ky = center(c, '#cf-knob')
    sr = rect(c, '#cf-slider')
    c.touch('touchStart', [(7, kx, ky)])
    for k in range(1, 11):
        c.touch('touchMove', [(7, kx + (sr[2]) * k / 10, ky)])
    c.touch('touchEnd', [])
    time.sleep(0.6)
    cmds = [json.loads(m['data'])['cmd'] for m in pubs(c, '/ugv/mission/command')]
    evs = [json.loads(m['data']) for m in pubs(c, '/ugv/override/event')]
    check(f'{tag}: resume = mission resume', cmds[-1:] == ['resume'], str(cmds))
    check(f'{tag}: reason + end events', [e['event'] for e in evs] == ['start', 'reason', 'end'] and evs[-1]['reason'] == 'wrong_path'
          and evs[-1]['outcome'] == 'resumed', json.dumps(evs)[-300:])
    check(f'{tag}: banner gone', not c.js("document.querySelector('#app').classList.contains('overriding')"))
    n = len(pubs(c, '/ugv/drive/sticks'))
    time.sleep(0.5)
    check(f'{tag}: no sticks sent in AUTO again', len(pubs(c, '/ugv/drive/sticks')) == n, f'{len(pubs(c, "/ugv/drive/sticks")) - n} more')
    # a gear tap takes over (and stops)
    gx, gy = center(c, '#gear button[data-g=N]')
    c.touch('touchStart', [(8, gx, gy)])
    c.touch('touchEnd', [])
    time.sleep(0.5)
    modes = [m['data'] for m in pubs(c, '/ugv/drive/mode')]
    st = json.loads(pubs(c, '/ugv/drive/sticks')[-1]['data'])
    check(f'{tag}: a gear tap takes over and stops', modes[-1] == 'MANUAL' and st['gear'] == 'N' and st['thr'] == 0 and st['speed'] == 0, f'{modes} {st}')
    # E-STOP ends it
    ex, ey = center(c, '#btn-estop')
    c.touch('touchStart', [(9, ex, ey)])
    c.touch('touchEnd', [])
    time.sleep(0.4)
    evs = [json.loads(m['data']) for m in pubs(c, '/ugv/override/event')]
    check(f'{tag}: E-STOP ends the override', evs[-1]['event'] == 'end' and evs[-1]['outcome'] == 'E-STOP', json.dumps(evs[-1]))
    errs = c.exceptions()
    check(f'{tag}: no page errors', not errs, ' | '.join(errs)[:500])
    c.close()


# ---------------------------------------------------------------------------------------------------------------
# DRONE mode (drone.js) on the fake drone link (fake.js: two drones and the swarm, as drone_link.sh answers)
# ---------------------------------------------------------------------------------------------------------------
DLAYOUT = [x for x in LAYOUT if x not in ('#stick-l .shead', '#stick-r .shead', '#gear .shead')] + [
    '#dstick-l', '#dstick-r', '#dstick-l .shead', '#dstick-r .shead', '#dcam', '#dhud', '#dplan', '#dswarm', '#dplantools',
    '#dswarmtools', '#dswmaptools', '#flymission']


def toolbar_fits(c, w):
    """The toolbar: its parts side by side, none over another, the E-STOP on the screen."""
    kids = c.js("[...document.querySelectorAll('#toolbar > *')].filter(e => getComputedStyle(e).display !== 'none' && !e.classList.contains('spacer'))"
                ".map(e => { const b = e.getBoundingClientRect(); return [e.id || e.className, b.left, b.right]; })")
    bad = [f'{a[0]} x {b[0]}' for a, b in zip(kids, kids[1:]) if b[1] < a[2] - 0.5]
    est = rect(c, '#btn-estop')
    return not bad and est[0] + est[2] <= w + 0.5, '; '.join(bad) + f' | E-STOP right {est[0] + est[2]:.0f} of {w}'


def tap(c, sel, touch=True, fid=5):
    x, y = center(c, sel)
    if touch:
        c.touch('touchStart', [(fid, x, y)])
        c.touch('touchEnd', [])
    else:
        c.mouse('mousePressed', x, y)
        c.mouse('mouseReleased', x, y)
    time.sleep(0.35)


def slide(c, touch=True):
    kx, ky = center(c, '#cf-knob')
    sr = rect(c, '#cf-slider')
    if touch:
        c.touch('touchStart', [(7, kx, ky)])
        for k in range(1, 11):
            c.touch('touchMove', [(7, kx + sr[2] * k / 10, ky)])
        c.touch('touchEnd', [])
    else:
        c.mouse('mousePressed', kx, ky)
        for k in range(1, 11):
            c.s('Input.dispatchMouseEvent', type='mouseMoved', x=kx + sr[2] * k / 10, y=ky, button='left')
        c.mouse('mouseReleased', kx + sr[2], ky)
    time.sleep(0.5)


def dsent(c, op):
    return c.js(f"window.__dsent.filter(m => m.op === {json.dumps(op)})")


def shown(c, sel):
    r = rect(c, sel)
    return bool(r) and r[4] != 'none' and r[2] > 0


def scenario_drone_shots(tag, w, h, touch):
    c = page(w, h, {'mode': 'drone'}, touch=touch)
    drive(c, mode='HOLD')
    time.sleep(0.8)
    check(f'{tag}: DRONE: the drone link up, the drone flown named', c.js("document.querySelector('#state-text').textContent").startswith('D1'),
          c.js("document.querySelector('#state-text').textContent"))
    views = [('fly', ''), ('flymap', "document.querySelector('#pip').click()"),
             ('ugvbig', "document.querySelector('#pip').click(); document.querySelector('#pip2').click()"),
             ('plan', "document.querySelector('#pip2').click(); document.querySelector('#btn-dplan').click()"),
             ('swarm', "document.querySelector('#fleet [data-i=swarm]').click()")]
    for name, js in views:
        if js:
            c.js(js)
        time.sleep(0.7)
        c.shot(f'{OUT}/{tag}_drone_{name}.png')
        bad = overlaps(c, DLAYOUT)
        check(f'{tag}: DRONE {name}: without overlaps', not bad, '; '.join(bad))
        ok, info = toolbar_fits(c, w)
        check(f'{tag}: DRONE {name}: the toolbar fits, E-STOP on screen', ok, info)
        if name == 'fly':
            check(f'{tag}: DRONE fly: the drone\'s sticks, not the UGV\'s; no gear, no horn',
                  shown(c, '#dstick-l') and shown(c, '#dstick-r') and not shown(c, '#stick-l') and not shown(c, '#gear') and not shown(c, '#horn-r'))
            check(f'{tag}: DRONE fly: take off, home, stop; photo, record, gimbal',
                  all(shown(c, s2) for s2 in ('#d-fly', '#d-rth', '#d-stop', '#dcam')) and not shown(c, '#act-hold'))
            check(f'{tag}: DRONE fly: D1 D2 SWARM in place of the link switch', shown(c, '#fleet') and not shown(c, '#net'))
        if name == 'plan':
            check(f'{tag}: DRONE plan: the panel and its tools, no sticks', shown(c, '#dplan') and shown(c, '#dplantools') and not shown(c, '#dstick-l'))
            p2 = c.js("(() => { const e = document.querySelector('#dplan'); return [e.scrollWidth, e.clientWidth]; })()")
            check(f'{tag}: DRONE plan: no sideways scroll in the panel', p2[0] <= p2[1] + 1, p2)
        if name == 'swarm':
            check(f'{tag}: DRONE swarm: the panel, both drones listed, the group buttons', shown(c, '#dswarm') and shown(c, '#dswarmtools')
                  and c.js("document.querySelectorAll('#sw-drones .swdr').length") == 2)
    labels = c.js("[...document.querySelectorAll('.mk-fleet b')].map(b => b.textContent).sort()")
    check(f'{tag}: the map names them: D1, D2, UGV', labels == ['D1', 'D2', 'UGV'], labels)
    errs = c.exceptions()
    check(f'{tag}: DRONE: no page errors', not errs, ' | '.join(errs)[:500])
    c.close()


def scenario_drone_fly(tag, w, h, touch=True):
    c = page(w, h, {'mode': 'teleop'}, touch=touch)
    drive(c, mode='MANUAL')
    time.sleep(0.6)
    # TELEOP -> DRONE: asks, then the UGV holds
    tap(c, '#mode button[data-v=drone]', touch)
    check(f'{tag}: DRONE asks first (slide)', c.js("document.querySelector('#confirm').classList.contains('show')"))
    slide(c, touch)
    modes = [m['data'] for m in pubs(c, '/ugv/drive/mode')]
    check(f'{tag}: TELEOP -> DRONE: the UGV holds', c.js("document.querySelector('#app').classList.contains('mode-drone')") and modes[-1:] == ['HOLD'], modes)
    drive(c, mode='MANUAL')   # even if the UGV stayed in MANUAL: its sticks at rest from here
    n0 = len(pubs(c, '/ugv/drive/sticks'))
    lx, ly = center(c, '#dstick-l')
    rx, ry = center(c, '#dstick-r')
    if touch:
        c.touch('touchStart', [(0, lx, ly)])
        c.touch('touchStart', [(0, lx, ly), (1, rx, ry)])
        for k in range(1, 7):
            c.touch('touchMove', [(0, lx, ly - 9 * k), (1, rx + 9 * k, ry - 6 * k)])
    else:
        c.mouse('mousePressed', lx, ly)
        for k in range(1, 7):
            c.s('Input.dispatchMouseEvent', type='mouseMoved', x=lx, y=ly - 9 * k, button='left')
    c.js("window.dispatchEvent(new KeyboardEvent('keydown', {code: 'KeyW'}))")
    time.sleep(0.6)
    st = dsent(c, 'sticks')
    last = st[-1]['v'] if st else None
    check(f'{tag}: DRONE: the sticks fly drone 1 (climb{", sideways, forward" if touch else ""})',
          last and st[-1]['drone'] == 0 and last[1] > 0.1 and (not touch or (last[2] > 0.1 and last[3] > 0.05)), last)
    gaps = [b['t'] - a['t'] for a, b in zip(st[-6:], st[-5:])]
    check(f'{tag}: DRONE: held sticks go out at least every 0.15 s', gaps and max(gaps) < 150, [round(g) for g in gaps])
    ugv = [json.loads(m['data']) for m in pubs(c, '/ugv/drive/sticks')[n0:]]
    check(f'{tag}: DRONE: the UGV gets nothing from the drone sticks or W (at rest, N)', ugv and all(
        m['thr'] == 0 and m['steer'] == 0 and m['speed'] == 0 and m['rotate'] == 0 and m['gear'] == 'N' for m in ugv), ugv[-1:] or 'none')
    c.js("window.dispatchEvent(new KeyboardEvent('keyup', {code: 'KeyW'}))")
    if touch:
        c.touch('touchEnd', [])
    else:
        c.mouse('mouseReleased', lx, ly - 54)
    time.sleep(0.4)
    st = dsent(c, 'sticks')
    check(f'{tag}: DRONE: released = centred', st and st[-1]['v'] == [0, 0, 0, 0], st[-1]['v'] if st else None)
    # take off drone 1
    drive(c, mode='HOLD')
    tap(c, '#d-fly', touch)
    check(f'{tag}: take off asks (slide)', c.js("document.querySelector('#confirm').classList.contains('show')"))
    slide(c, touch)
    cmds = [(m['drone'], m['name']) for m in dsent(c, 'command')]
    check(f'{tag}: take off sent to drone 1', (0, 'takeoff') in cmds, cmds)
    time.sleep(0.5)
    check(f'{tag}: the left button becomes Land', 'Land' in c.js("document.querySelector('#d-fly').textContent"))
    # D2: the sticks go to drone 2
    tap(c, '#fleet button[data-i="1"]', touch)
    if touch:
        c.touch('touchStart', [(3, rx, ry)])
        for k in range(1, 4):
            c.touch('touchMove', [(3, rx, ry - 12 * k)])
        time.sleep(0.3)
        c.touch('touchEnd', [])
        time.sleep(0.3)
        st = dsent(c, 'sticks')
        check(f'{tag}: D2 picked: the sticks fly drone 2', any(m['drone'] == 1 and m['v'][3] > 0.1 for m in st), st[-1] if st else None)
    # E-STOP: the UGV stops, the drones hover
    tap(c, '#btn-estop', touch)
    es = pubs(c, '/ugv/estop')
    sws = [m.get('cmd') for m in dsent(c, 'swarm')]
    check(f'{tag}: E-STOP in DRONE: the UGV E-STOP and both drones stop', es and es[-1]['data'] is True and 'stopAll' in sws, sws)
    # SWARM: a direction, start, stop
    tap(c, '#fleet button[data-i=swarm]', touch)
    check(f'{tag}: SWARM: the panel', shown(c, '#dswarm'))
    tap(c, '#dswarm .swdirs button[data-dir=left]', touch)
    tap(c, '#sw-start', touch)
    time.sleep(0.3)
    tap(c, '#sw-halt', touch)
    sws = [(m.get('cmd'), m.get('arg')) for m in dsent(c, 'swarm')]
    check(f'{tag}: SWARM: left, start, stop', ('dir', 'left') in sws and ('start', None) in sws and ('stop', None) in sws, sws[-4:])
    # PLAN: a waypoint on the map, flown by drone 1 (drone 2 is on the ground: refused here, with the reason)
    tap(c, '#fleet button[data-i=swarm]', touch)   # back to flying
    tap(c, '#btn-dplan', touch)
    check(f'{tag}: PLAN: the panel', shown(c, '#dplan'))
    mx, my = w * 0.35, h * 0.55
    c.mouse('mousePressed', mx, my)
    c.mouse('mouseReleased', mx, my)
    time.sleep(0.4)
    check(f'{tag}: PLAN: a click on the map adds a waypoint', c.js("document.querySelectorAll('#dwplist .wp').length") == 1,
          c.js("document.querySelector('#dp-count').textContent"))
    tap(c, '#dp-fly', touch)
    check(f'{tag}: PLAN: drone 2 on the ground: no mission, the reason', not dsent(c, 'mission')
          and 'Take off first' in c.js("document.querySelector('#toasts').textContent"))
    c.js("document.querySelector('#fleet [data-i=\"0\"]').click()")
    time.sleep(0.3)
    tap(c, '#dp-fly', touch)
    if c.js("document.querySelector('#confirm').classList.contains('show')"):
        slide(c, touch)
    ms = dsent(c, 'mission')
    check(f'{tag}: PLAN: drone 1 flies it', ms and ms[-1]['drone'] == 0 and len(ms[-1]['points']) == 1, ms[-1:] or 'none')
    # the camera: the UGV's big, then the drone's again
    tap(c, '#dp-close', touch)
    c.js("document.querySelector('#app').classList.contains('main-map') && document.querySelector('#pip').click()")
    time.sleep(0.3)
    tap(c, '#pip2', touch)
    subs = c.js('Object.keys(window.__subs)')
    check(f'{tag}: the UGV\'s camera big: subscribed for the big picture', not c.js("document.querySelector('#app').classList.contains('drone-big')")
          and '/ugv/cam/cctv/image_raw/compressed' in subs, subs)
    tap(c, '#pip2', touch)
    check(f'{tag}: the drone\'s camera big again', c.js("document.querySelector('#app').classList.contains('drone-big')"))
    # settings: video only, or the flight log too
    c.js("document.querySelector('#btn-settings').click()")
    time.sleep(0.4)
    check(f'{tag}: Settings: the drone part with the flight-log switch', shown(c, '#dset') and shown(c, '#dset-flog'))
    c.js("document.querySelector('#dset-flog').click()")
    time.sleep(0.4)
    sets = [(m['key'], m['value']) for m in dsent(c, 'set')]
    check(f'{tag}: Flight log off: video only (sent to the drone link)', ('flightLog', '0') in sets, sets)
    c.js("document.querySelector('#set-close').click()")
    time.sleep(0.3)
    # back to TELEOP with drone 1 flying: it says so
    c.js("document.querySelector('#btn-estop').classList.contains('on') && 0")
    tap(c, '#mode button[data-v=teleop]', touch)
    warn = c.js("document.querySelector('#cf-warn').hidden ? '' : document.querySelector('#cf-warn').textContent")
    check(f'{tag}: leaving DRONE with a drone in the air: it says so', 'Drone 1' in warn and 'hover' in warn, warn)
    slide(c, touch)
    check(f'{tag}: TELEOP again: the UGV\'s sticks', c.js("document.querySelector('#app').classList.contains('mode-teleop')") and shown(c, '#stick-l')
          and not shown(c, '#dstick-l'))
    n = len(dsent(c, 'sticks'))
    lx, ly = center(c, '#stick-l')
    if touch:
        c.touch('touchStart', [(4, lx, ly)])
        for k in range(1, 5):
            c.touch('touchMove', [(4, lx, ly - 10 * k)])
        time.sleep(0.4)
        c.touch('touchEnd', [])
    time.sleep(0.2)
    check(f'{tag}: TELEOP: the sticks send nothing to the drones', len(dsent(c, 'sticks')) == n, len(dsent(c, 'sticks')) - n)
    errs = c.exceptions()
    check(f'{tag}: DRONE fly: no page errors', not errs, ' | '.join(errs)[:500])
    c.close()


def scenario_drone_nolink(tag, w, h):
    c = page(w, h, {'mode': 'drone', 'droneDown': True})
    time.sleep(1.0)
    check(f'{tag}: no drone link: said so', c.js("document.querySelector('#state-text').textContent") == 'No drone link'
          and 'No drone link' in c.js("document.querySelector('#warnings').textContent"))
    tap(c, '#d-fly')
    check(f'{tag}: no drone link: take off says why', 'drone_link.sh' in c.js("document.querySelector('#toasts').textContent")
          and not c.js("document.querySelector('#confirm').classList.contains('show')"))
    c.shot(f'{OUT}/{tag}_drone_nolink.png')
    errs = c.exceptions()
    check(f'{tag}: no drone link: no page errors', not errs, ' | '.join(errs)[:500])
    c.close()


def scenario_settings(tag, w, h, touch):
    """A quick tap (or a click) opens Settings and it stays open, in every mode (2026-12-15: on the phone it opened
    only with a long press: the browser's own click after the tap landed on the scrim the tap had just shown)."""
    for mode in ('teleop', 'auto', 'drone'):
        c = page(w, h, {'mode': mode}, touch=touch)
        time.sleep(0.4)
        tap(c, '#btn-settings', touch)
        time.sleep(0.6)
        check(f'{tag}: {mode}: Settings opens with a {"quick tap" if touch else "click"} and stays open',
              c.js("document.querySelector('#settings').classList.contains('show')"))
        if mode == 'drone':
            check(f'{tag}: drone: its part of Settings (the flight-log switch)', shown(c, '#dset') and shown(c, '#dset-flog'))
        x = 30 if w > 400 else 10
        if touch:
            c.touch('touchStart', [(8, x, h / 2)]); c.touch('touchEnd', [])
        else:
            c.mouse('mousePressed', x, h / 2); c.mouse('mouseReleased', x, h / 2)
        time.sleep(0.5)
        check(f'{tag}: {mode}: a tap beside it closes it', not c.js("document.querySelector('#settings').classList.contains('show')"))
        tap(c, '#btn-settings', touch)
        time.sleep(0.4)
        tap(c, '#set-close', touch)
        check(f'{tag}: {mode}: opens again, and its X closes it', not c.js("document.querySelector('#settings').classList.contains('show')"))
        errs = c.exceptions()
        check(f'{tag}: {mode}: settings: no page errors', not errs, ' | '.join(errs)[:300])
        c.close()


def scenario_remote(tag, w, h, touch):
    """No 2.4 GHz beside Starlink, no channel numbers by the sticks; Remote (left) is the 2.4 GHz mode."""
    c = page(w, h, {'mode': 'teleop'}, touch=touch)
    drive(c, mode='MANUAL')
    time.sleep(0.5)
    check(f'{tag}: the link switch is 4G | STARLINK only', c.js("[...document.querySelectorAll('#net button')].map(b => b.dataset.v).join()") == '4g,starlink')
    labels = c.js("[...document.querySelectorAll('.stick .shead, .gearsw .shead')].map(e => e.textContent.trim())")
    check(f'{tag}: no CH1-CH4 / SC by the sticks', not any(__import__('re').search(r'CH\d|\bSC\b', t) for t in labels), labels)
    tap(c, '#act-rc', touch)
    modes = [m['data'] for m in pubs(c, '/ugv/drive/mode')]
    check(f'{tag}: Remote = the remote drives (RC, 2.4 GHz)', modes[-1:] == ['RC'], modes)
    c.js("window.__state.drive.teensy.host = false; window.__state.drive.teensy.remote = {gear: 'D', thr: 20, steer: 0, speed: 0, rotate: 0}")
    time.sleep(0.6)
    check(f'{tag}: Remote lit while the remote drives', c.js("document.querySelector('#act-rc').classList.contains('lit')"))
    check(f'{tag}: Remote still there in teleoperation', shown(c, '#act-rc'))
    errs = c.exceptions()
    check(f'{tag}: remote: no page errors', not errs, ' | '.join(errs)[:300])
    c.close()


def scenario_rear(tag, w, h):
    c = page(w, h, {'mode': 'teleop'})
    drive(c, mode='MANUAL')
    time.sleep(1.0)
    subs = c.js('Object.keys(window.__subs)')
    check(f'{tag}: rear window subscribes the rear camera', '/ugv/cam/rear/image_raw/compressed' in subs, str(subs))
    shown = c.js("(() => { const i = document.querySelector('#v2img'); return !!i.getAttribute('src') && document.querySelector('#v2-none').style.display === 'none'; })()")
    check(f'{tag}: rear picture shown', shown)
    c.shot(f'{OUT}/{tag}_teleop.png')
    bad = overlaps(c, LAYOUT)
    check(f'{tag}: teleoperation layout without overlaps', not bad, '; '.join(bad))
    px, py = center(c, '#pip2')
    c.touch('touchStart', [(0, px, py)])
    c.touch('touchEnd', [])
    time.sleep(0.8)
    subs = c.js('Object.keys(window.__subs)')
    name = c.js("document.querySelector('#v2-name').textContent")
    check(f'{tag}: tap = rear big, the window shows front', 'rear' in c.js("JSON.parse(localStorage.getItem('ugv.cam'))") and name == 'FRONT'
          and '/ugv/cam/cctv/image_raw/compressed' in subs and '/ugv/cam/rear/image_raw/compressed' in subs, f'{name} {subs}')
    c.js("document.querySelector('[data-key=rear]').click()")
    time.sleep(0.6)
    subs = c.js('Object.keys(window.__subs)')
    check(f'{tag}: rear window off = its subscription gone, the big one kept',
          '/ugv/cam/cctv/image_raw/compressed' not in subs and '/ugv/cam/rear/image_raw/compressed' in subs
          and rect(c, '#pip2')[4] == 'none', str(subs))
    errs = c.exceptions()
    check(f'{tag}: no page errors', not errs, ' | '.join(errs)[:500])
    c.close()


def scenario_shots(tag, w, h, touch):
    for mode, panel in (('teleop', 'open'), ('auto', 'open'), ('auto', 'hidden')):
        c = page(w, h, {'mode': mode, 'panel': panel}, touch=touch)
        drive(c, mode='MANUAL' if mode == 'teleop' else 'AUTO')
        mission(c, state='RUNNING', message='following the road: 515 m to go', progress=PROGRESS)
        time.sleep(0.8)
        c.shot(f'{OUT}/{tag}_{mode}_{panel}.png')
        bad = overlaps(c, LAYOUT)
        check(f'{tag}: {mode}/{panel} without overlaps', not bad, '; '.join(bad))
        (lx, ly), (rx, ry) = center(c, '#stick-l'), center(c, '#stick-r')
        d2 = lambda a, b: (a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2  # noqa: E731
        hl, hr = center(c, '#horn-l'), center(c, '#horn-r')
        check(f'{tag}: {mode}/{panel} a horn circle by each stick', d2(hl, (lx, ly)) < d2(hl, (rx, ry)) and d2(hr, (rx, ry)) < d2(hr, (lx, ly)))
        check(f'{tag}: {mode}/{panel} the horn circles plain and see-through, no road legend',
              c.js("[...document.querySelectorAll('.horn')].every(b => b.childElementCount === 0 && !b.textContent.trim()"
                   " && +(getComputedStyle(b).backgroundColor.match(/[\\d.]+(?=\\))/) || [1])[0] < 0.25)"
                   " && document.querySelectorAll('.horn').length === 2 && !document.querySelector('.legend')"))
        drone_bits = c.js("['#dstick-l', '#dstick-r', '#d-fly', '#dcam', '#fleet', '#btn-dplan', '#st-dbat', '#dplan', '#dswarm', '#dhud']"
                          ".filter(s => { const e = document.querySelector(s); return e && getComputedStyle(e).display !== 'none'; })")
        check(f'{tag}: {mode}/{panel} nothing of DRONE shows', not drone_bits, drone_bits)
        errs = c.exceptions()
        check(f'{tag}: {mode}/{panel} no page errors', not errs, ' | '.join(errs)[:400])
        c.close()


SIZES = {'redmi': (873, 394, True), 'phone': (923, 415, True), 'smallphone': (760, 360, True), 'phone800': (800, 360, True), 'pixel5': (851, 393, True), 'tablet': (1280, 800, True), 'desk1280': (1280, 720, False),
         'desk1920': (1920, 1080, False), 'desk1366': (1366, 768, False)}
if __name__ == '__main__':
    for name, (w, h, t) in SIZES.items():
        if WANT and not (WANT & {name, 'all'}) and not any(x.startswith(name + ':') for x in WANT):
            continue
        sel = {x.split(':', 1)[1] for x in WANT if x.startswith(name + ':')}
        run = lambda k: not sel or k in sel  # noqa: E731
        if run('shots'):
            scenario_shots(name, w, h, t)
        if t and run('multitouch'):
            scenario_multitouch(name, w, h)
        if t and run('sticks'):
            scenario_two_sticks(name, w, h)
        if t and run('horn'):
            scenario_horn(name, w, h)
        if t and run('override'):
            scenario_override(name, w, h, 'open')
            scenario_override(name, w, h, 'hidden')
        if run('drone'):
            scenario_drone_shots(name, w, h, t)
        if run('dronefly'):
            scenario_drone_fly(name, w, h, t)
            if t and name in ('redmi', 'tablet'):
                scenario_drone_nolink(name, w, h)
        if run('settings'):
            scenario_settings(name, w, h, t)
        if run('remote'):
            scenario_remote(name, w, h, t)
        if run('rear'):
            scenario_rear(name, w, h)

    bad = [r for r in RESULTS if not r[1]]
    print(f'\n{len(RESULTS) - len(bad)}/{len(RESULTS)} passed')
    sys.exit(1 if bad else 0)
