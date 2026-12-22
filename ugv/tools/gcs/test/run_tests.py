"""The console (web/) in headless Chrome, on a fake vehicle: no network, nothing reaches a live rosbridge.

    python3 ugv/tools/gcs/test/run_tests.py                       every screen size, every scenario
    python3 ugv/tools/gcs/test/run_tests.py phone tablet          some sizes (redmi phone smallphone phone800 pixel5 tablet
                                                                  desk1280 desk1366 desk1920)
    python3 ugv/tools/gcs/test/run_tests.py phone:multitouch      one scenario at one size (shots multitouch sticks
                                                                  horn override rear drone dronefly settings remote
                                                                  onedriver estop trail hcal)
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
    if preset.get('role', 'D') == 'D':          # every console starts as S (2026-12-17): the scenarios drive, so D first
        c.js("document.querySelector('#role button[data-v=D]').click()")
        time.sleep(0.6)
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


LAYOUT = ['#stick-l', '#stick-r', '#gear', '#horn-l', '#horn-r', '#stick-l .shead', '#stick-r .shead', '#gear .shead', '#pip', '#pip2', '#pip3', '.tgroup:first-child', '#bottom .tgroup:last-child',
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
    # Full stick = full power (the throttle scale's default, 100 % since 2026-12-22): D, then the pivot in N
    big = 4 * (w + h)
    c.touch('touchStart', [(0, lx, ly)])
    c.touch('touchMove', [(0, lx, ly - big)])
    time.sleep(0.4)
    last = json.loads(pubs(c, '/ugv/drive/sticks')[-1]['data'])
    check(f'{tag}: full stick in D = 100 % throttle', last['gear'] == 'D' and last['thr'] == 100, json.dumps(last))
    c.touch('touchEnd', [])
    time.sleep(0.2)
    gx, gy = center(c, '#gear button[data-g=N]')
    c.touch('touchStart', [(9, gx, gy)])
    c.touch('touchEnd', [])
    time.sleep(0.2)
    c.touch('touchStart', [(0, lx, ly), (1, rx, ry)])
    c.touch('touchMove', [(0, lx - big, ly), (1, rx, ry - big)])
    time.sleep(0.4)
    last = json.loads(pubs(c, '/ugv/drive/sticks')[-1]['data'])
    check(f'{tag}: full pivot = 100 % rotation speed, full rotate', last['gear'] == 'N' and last['speed'] == 100 and
          last['rotate'] == -100 and last['thr'] == 0, json.dumps(last))
    c.touch('touchEnd', [])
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
    c = page(w, h, {'mode': 'drone', 'camwin': 2}, touch=touch)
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
    c = page(w, h, {'mode': 'teleop', 'camwin': 2}, touch=touch)
    drive(c, mode='MANUAL')
    time.sleep(0.6)
    tap(c, '#gear button[data-g=N]', touch)        # this console drives the UGV (it has the drive)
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
    # auto_rf_teensy.cpp (2026-12-22): the sticks at most 30 km/h; the remote's own safe build (lim < 100) shows its %
    tile = "[document.querySelector('#t4').textContent, document.querySelector('#t4-u').textContent].join(' ')"
    c.js("Object.assign(window.__state.drive.teensy, {fw: 'auto_rf', vmax: 30, gcap: 100, lim: 100, host: true})")
    time.sleep(0.6)
    check(f'{tag}: SPEED CAP = 30 km/h (auto_rf)', c.js(tile) == '30 km/h', c.js(tile))
    c.js("Object.assign(window.__state.drive.teensy, {host: false, lim: 10})")
    time.sleep(0.6)
    check(f'{tag}: SPEED CAP = the remote\'s 10 % (rear safe build)', c.js(tile) == '10 %', c.js(tile))
    errs = c.exceptions()
    check(f'{tag}: remote: no page errors', not errs, ' | '.join(errs)[:300])
    c.close()


def _role(c):
    return c.js("({ d: document.querySelector('#role button[data-v=D]').classList.contains('on'),"
                " s: document.querySelector('#role button[data-v=S]').classList.contains('on'),"
                " taken: document.querySelector('#role button[data-v=D]').classList.contains('taken'),"
                " cls: document.querySelector('#app').classList.contains('role-s') ? 'S' : 'D' })")


def _toasts(c):
    return c.js("document.querySelector('#toasts').textContent")


def scenario_one_driver(tag, w, h, touch):
    """D / S (2026-12-17): every console starts as S and sends nothing that moves the vehicle; D only while no other
    console is the driver; the driver's sticks carry its id; S lets go (the vehicle holds); another console taking
    it over; the E-STOP: pressed by anyone, released by the driver; with an older drive node the consoles keep it."""
    c = page(w, h, {'mode': 'teleop', 'role': 'S'}, touch=touch)
    drive(c, mode='HOLD')
    time.sleep(0.4)
    r = _role(c)
    check(f'{tag}: starts as S (subscriber)', r['s'] and not r['d'] and r['cls'] == 'S', r)
    check(f'{tag}: S: the sticks dimmed, no horn circles', c.js("document.querySelector('#stick-l').classList.contains('off')")
          and not shown(c, '#horn-l') and not shown(c, '#horn-r'))
    n_st, n_mode = len(pubs(c, '/ugv/drive/sticks')), len(pubs(c, '/ugv/drive/mode'))
    tap(c, '#gear button[data-g=D]', touch)
    sx, sy = center(c, '#stick-l')
    if touch:
        c.touch('touchStart', [(3, sx, sy)])
        c.touch('touchMove', [(3, sx, sy - 40)])
        c.touch('touchEnd', [])
    time.sleep(0.4)
    tap(c, '#mode button[data-v="auto"]', touch)
    time.sleep(0.4)
    check(f'{tag}: S: sticks, gear and mode send nothing; the mode is only the view, without asking',
          len(pubs(c, '/ugv/drive/sticks')) == n_st and len(pubs(c, '/ugv/drive/mode')) == n_mode
          and c.js("document.querySelector('#app').classList.contains('mode-auto')")
          and not c.js("document.querySelector('#confirm').classList.contains('show')"),
          (len(pubs(c, '/ugv/drive/sticks')) - n_st, len(pubs(c, '/ugv/drive/mode')) - n_mode))
    check(f'{tag}: S: says why', 'Subscriber (S)' in _toasts(c), _toasts(c))
    mission(c, state='READY', message='route ready')
    time.sleep(0.3)
    tap(c, '#act-start', touch)
    time.sleep(0.3)
    check(f'{tag}: S: Start sends nothing, asks nothing', not pubs(c, '/ugv/mission/command')
          and not c.js("document.querySelector('#confirm').classList.contains('show')"))
    wt = c.js("document.querySelector('#warnings').textContent")
    check(f'{tag}: S: says nobody drives', 'nobody drives' in wt, wt)
    # another console is the driver: D refused
    c.js("window.__state.drive.driver = {id: 'other1', name: 'POCO X7', age_s: 0.2, since_s: 30}")
    time.sleep(0.4)
    r = _role(c)
    wt = c.js("document.querySelector('#warnings').textContent")
    check(f'{tag}: another console drives: the amber dot on D, its name', r['taken'] and 'POCO X7 drives' in wt, (r, wt))
    tap(c, '#role button[data-v=D]', touch)
    time.sleep(0.5)
    claims = [json.loads(m['data']) for m in pubs(c, '/ugv/drive/driver')]
    check(f'{tag}: D while it drives: refused, no claim sent, still S', not claims and _role(c)['s']
          and 'POCO X7 is the driver' in _toasts(c), (claims, _toasts(c)))
    # it lets go: D granted by the vehicle
    c.js("window.__state.drive.driver = null")
    time.sleep(0.3)
    tap(c, '#role button[data-v=D]', touch)
    time.sleep(0.7)
    claims = [json.loads(m['data']) for m in pubs(c, '/ugv/drive/driver')]
    me = claims[0]['id'] if claims else ''
    r = _role(c)
    check(f'{tag}: free: D asked (claim) and granted', claims and claims[0]['op'] == 'claim' and r['d'] and r['cls'] == 'D'
          and c.js('window.__state.drive.driver && window.__state.drive.driver.id') == me, (claims[:2], r))
    time.sleep(1.2)
    beats = [x for x in (json.loads(m['data']) for m in pubs(c, '/ugv/drive/driver')) if x['op'] == 'beat']
    check(f'{tag}: the driver says it is there every second', len(beats) >= 1, len(beats))
    # the driver: TELEOP drives, sticks with its id
    tap(c, '#mode button[data-v="teleop"]', touch)
    if c.js("document.querySelector('#confirm').classList.contains('show')"):
        slide(c, touch)
    time.sleep(0.5)
    tap(c, '#gear button[data-g=D]', touch)
    time.sleep(0.5)
    st = [json.loads(m['data']) for m in pubs(c, '/ugv/drive/sticks')]
    check(f'{tag}: D: MANUAL, sticks with its id', c.js('window.__state.drive.mode') == 'MANUAL' and st and st[-1]['src'] == me
          and st[-1]['gear'] == 'D', (c.js('window.__state.drive.mode'), st[-1:]))
    check(f'{tag}: D: the horn circles back', shown(c, '#horn-l') and shown(c, '#horn-r'))
    # the vehicle gives it to another console (this one's link dropped for 5 s): S here
    c.js("window.__state.drive.driver = {id: 'other1', name: 'POCO X7', age_s: 0, since_s: 0}")
    time.sleep(0.8)
    n = len(pubs(c, '/ugv/drive/sticks'))
    time.sleep(0.6)
    check(f'{tag}: taken over: S here, sticks stop, it says who', _role(c)['s'] and len(pubs(c, '/ugv/drive/sticks')) == n
          and 'POCO X7 is the driver now' in _toasts(c), (_role(c), len(pubs(c, '/ugv/drive/sticks')) - n))
    # free again: D; then S in MANUAL: asks, the vehicle holds, release
    c.js("window.__state.drive.driver = null")
    time.sleep(0.3)
    tap(c, '#role button[data-v=D]', touch)
    time.sleep(0.7)
    drive(c, mode='MANUAL')
    time.sleep(0.3)
    tap(c, '#role button[data-v=S]', touch)
    time.sleep(0.3)
    asked = c.js("document.querySelector('#confirm').classList.contains('show')")
    slide(c, touch)
    time.sleep(0.5)
    rel = [x for x in (json.loads(m['data']) for m in pubs(c, '/ugv/drive/driver')) if x['op'] == 'release']
    check(f'{tag}: S while driving: asks, HOLD, lets go', asked and pubs(c, '/ugv/drive/mode')[-1]['data'] == 'HOLD' and rel
          and _role(c)['s'] and c.js('window.__state.drive.driver') is None, (asked, pubs(c, '/ugv/drive/mode')[-1:], rel))
    # the E-STOP: a subscriber presses it, only the driver releases it
    tap(c, '#btn-estop', touch)
    time.sleep(0.4)
    es = [m['data'] for m in pubs(c, '/ugv/estop')]
    check(f'{tag}: S: E-STOP pressed', es and es[-1] is True, es[-3:])
    time.sleep(0.6)
    tap(c, '#btn-estop', touch)
    time.sleep(0.4)
    check(f'{tag}: S: E-STOP not released (the driver does)', not c.js("document.querySelector('#confirm').classList.contains('show')")
          and pubs(c, '/ugv/estop')[-1]['data'] is True)
    # DRONE: a subscriber does not fly
    c.js("window.__state.drive.estop = false")
    tap(c, '#mode button[data-v="drone"]', touch)
    time.sleep(1.0)
    if shown(c, '#d-fly'):
        tap(c, '#d-fly', touch)
        time.sleep(0.4)
        check(f'{tag}: S in DRONE: Take off sends nothing, asks nothing', not dsent(c, 'command')
              and not c.js("document.querySelector('#confirm').classList.contains('show')"), dsent(c, 'command'))
    errs = c.exceptions()
    check(f'{tag}: D / S: no page errors', not errs, ' | '.join(errs)[:300])
    c.close()
    # a drive node from before (no lock): D at once; another console's beats keep this one S
    c = page(w, h, {'mode': 'teleop', 'role': 'S', 'oldDrive': True}, touch=touch)
    time.sleep(0.3)
    c.js("window.__push('/ugv/drive/driver', {data: JSON.stringify({op: 'beat', id: 'other2', name: 'Galaxy Tab'})})")
    time.sleep(0.3)
    tap(c, '#role button[data-v=D]', touch)
    time.sleep(0.4)
    check(f'{tag}: older drive node: another console beats: D refused', _role(c)['s'] and 'Galaxy Tab is the driver' in _toasts(c), _toasts(c))
    c.js("window.__push('/ugv/drive/driver', {data: JSON.stringify({op: 'release', id: 'other2', name: 'Galaxy Tab'})})")
    time.sleep(0.3)
    tap(c, '#role button[data-v=D]', touch)
    time.sleep(0.4)
    check(f'{tag}: older drive node: free: D at once', _role(c)['d'], _role(c))
    errs = c.exceptions()
    check(f'{tag}: older drive node: no page errors', not errs, ' | '.join(errs)[:300])
    c.close()


def scenario_estop_sync(tag, w, h, touch):
    """E-STOP: sent until the vehicle has it, then not again; every console follows the vehicle's E-STOP (2026-12-16:
    a console left with its E-STOP on sent it every 0.5 s and locked the vehicle for the others)."""
    c = page(w, h, {'mode': 'teleop'}, touch=touch)
    drive(c, mode='MANUAL')
    time.sleep(0.5)
    tap(c, '#btn-estop', touch)
    time.sleep(1.2)
    n = len(pubs(c, '/ugv/estop'))
    time.sleep(1.5)
    check(f'{tag}: E-STOP: sent until the vehicle has it, then no more', c.js('window.__state.drive.estop') is True
          and len(pubs(c, '/ugv/estop')) == n, len(pubs(c, '/ugv/estop')) - n)
    c.js("window.__state.drive.estop = false")       # released on another console
    time.sleep(0.6)
    check(f'{tag}: released on another console: off here too, not sent again', not c.js("document.querySelector('#btn-estop').classList.contains('on')")
          and c.js('window.__state.drive.estop') is False)
    c.js("window.__state.drive.estop = true; window.__state.drive.mode = 'HOLD'")   # pressed on another console
    time.sleep(0.6)
    check(f'{tag}: pressed on another console: shown here', c.js("document.querySelector('#btn-estop').classList.contains('on')")
          and 'another console' in c.js("document.querySelector('#toasts').textContent"))
    tap(c, '#btn-estop', touch)
    check(f'{tag}: and released from here (slide)', c.js("document.querySelector('#confirm').classList.contains('show')"))
    slide(c, touch)
    time.sleep(0.4)
    check(f'{tag}: released: the vehicle too', c.js('window.__state.drive.estop') is False
          and not c.js("document.querySelector('#btn-estop').classList.contains('on')"))
    tap(c, '#mode button[data-v=teleop]', touch)
    slide(c, touch)
    time.sleep(0.4)
    check(f'{tag}: a mode again after the release', c.js('window.__state.drive.mode') == 'MANUAL', c.js('window.__state.drive.mode'))
    # an older app somewhere keeps sending true every 0.5 s
    c.js("window.__stuck = setInterval(() => { window.__state.drive.estop = true; window.__state.drive.mode = 'HOLD'; }, 500)")
    time.sleep(2.2)
    check(f'{tag}: a console that keeps sending E-STOP: shown, and said', c.js("document.querySelector('#btn-estop').classList.contains('on')")
          and 'keeps sending' in c.js("document.querySelector('#toasts').textContent"), c.js("document.querySelector('#toasts').textContent")[-200:])
    c.js("clearInterval(window.__stuck)")
    errs = c.exceptions()
    check(f'{tag}: estop sync: no page errors', not errs, ' | '.join(errs)[:300])
    c.close()


def scenario_trail_and_remote(tag, w, h, touch):
    """The map's Clear: the trail goes, then draws again from the vehicle's moves, also after a reload. The remote
    over Ethernet: what the front Teensy reports says why it is lost."""
    c = page(w, h, {'mode': 'auto', 'panel': 'hidden'}, touch=touch)
    drive(c, mode='AUTO')
    trail = [[-6.93503 + i * 0.00005, 107.65045] for i in range(30)]
    c.js("window.__push('/ugv/mission/geometry', {data: JSON.stringify({trail: %s, segments: [], waypoints: []})})" % json.dumps(trail))
    time.sleep(0.6)
    plen = lambda: c.js("Math.round(Math.max(0, ...[...document.querySelectorAll('path')].filter(p => p.getAttribute('stroke') === '#2ee6a6').map(p => { try { return p.getTotalLength(); } catch (e) { return 0; } })))")  # noqa: E731
    before = plen()
    tap(c, '#mt-clear' if shown(c, '#mt-clear') else '#plan-tab', touch)     # on a phone: from the mission panel
    if not shown(c, '#pt-trail') or shown(c, '#mt-clear'):
        pass
    else:
        tap(c, '#pt-trail', touch)
    time.sleep(0.4)
    after = plen()
    check(f'{tag}: Clear: the trail goes from the map', before > 40 and after < 2, (before, after))
    c.js("window.__push('/ugv/mission/geometry', {data: JSON.stringify({trail: %s, segments: [], waypoints: []})})" % json.dumps(trail))
    for k in range(1, 6):
        c.js(f"window.__state.mission.vehicle.lat = -6.93503 + {k} * 0.0001")
        time.sleep(0.35)
    grown = plen()
    check(f'{tag}: then it draws again from the vehicle, not the old trail', 5 < grown < before, (grown, before))
    c.goto(c.url if hasattr(c, 'url') else c.js('location.href'))
    time.sleep(1.2)
    check(f'{tag}: still cleared after a reload', 5 < plen() < before, plen())
    c.close()
    # the remote over Ethernet: auto_rf's fields
    c = page(w, h, {'mode': 'teleop'}, touch=touch)
    c.js("Object.assign(window.__state.drive.teensy, {fw: 'auto_rf', rx: false, rf: {src: 'DGX', eth: '1', rfage: '99999', rfpk: '0', rfbad: '0', rfst: 'LOST', rfhost: '0'}})")
    time.sleep(0.6)
    wt = c.js("document.querySelector('#warnings').textContent")
    check(f'{tag}: remote lost, no packets at the front: said so', 'no packets from the rear Teensy' in wt, wt)
    c.js("Object.assign(window.__state.drive.teensy.rf, {eth: '0'})")
    time.sleep(0.5)
    wt = c.js("document.querySelector('#warnings').textContent")
    check(f'{tag}: the front with no Ethernet link: said so', 'no Ethernet link' in wt, wt)
    c.js("Object.assign(window.__state.drive.teensy.rf, {eth: '1', rfpk: '500', rfage: '20', rfst: 'LOST'})")
    time.sleep(0.5)
    wt = c.js("document.querySelector('#warnings').textContent")
    check(f'{tag}: packets, but the rear hears no TX16S: said so', 'hears no TX16S' in wt, wt)
    errs = c.exceptions()
    check(f'{tag}: trail / remote: no page errors', not errs, ' | '.join(errs)[:300])
    c.close()


def scenario_rear(tag, w, h):
    """Settings › Camera windows: 1 (the default) streams only the big camera; 2 adds the rear one, 3 one more."""
    c = page(w, h, {'mode': 'teleop'})
    drive(c, mode='MANUAL')
    time.sleep(1.0)
    subs = c.js('Object.keys(window.__subs)')
    cams = sorted(t for t in subs if t.startswith('/ugv/cam/'))
    check(f'{tag}: camera windows 1 (default): only the big camera streams', cams == ['/ugv/cam/cctv/image_raw/compressed']
          and rect(c, '#pip2')[4] == 'none' and rect(c, '#pip3')[4] == 'none', str(cams))
    c.js("document.querySelector('#set-camwin button[data-v=\"2\"]').click()")
    time.sleep(1.0)
    subs = c.js('Object.keys(window.__subs)')
    check(f'{tag}: camera windows 2: the rear camera in the second window', '/ugv/cam/rear/image_raw/compressed' in subs
          and rect(c, '#pip2')[4] != 'none', str(subs))
    shown = c.js("(() => { const i = document.querySelector('#v2img'); return !!i.getAttribute('src') && document.querySelector('#v2-none').style.display === 'none'; })()")
    check(f'{tag}: rear picture shown', shown)
    bad = overlaps(c, LAYOUT)
    check(f'{tag}: camera windows 2: layout without overlaps', not bad, '; '.join(bad))
    px, py = center(c, '#pip2')
    c.touch('touchStart', [(0, px, py)])
    c.touch('touchEnd', [])
    time.sleep(0.8)
    subs = c.js('Object.keys(window.__subs)')
    check(f'{tag}: tap = rear big, the window shows front', c.js("document.querySelector('#v2-name').textContent") == 'FRONT'
          and '/ugv/cam/rear/image_raw/compressed' in subs and '/ugv/cam/cctv/image_raw/compressed' in subs,
          str(subs))
    c.js("document.querySelector('#set-camwin button[data-v=\"3\"]').click()")
    time.sleep(1.0)
    subs = c.js('Object.keys(window.__subs)')
    cams = sorted(t for t in subs if t.startswith('/ugv/cam/'))
    check(f'{tag}: camera windows 3: three cameras, each once', len(cams) == 3 and rect(c, '#pip3')[4] != 'none', str(cams))
    c.shot(f'{OUT}/{tag}_camwin3.png')
    bad = overlaps(c, LAYOUT)
    check(f'{tag}: camera windows 3: layout without overlaps', not bad, '; '.join(bad))
    c.js("document.querySelector('#set-camwin button[data-v=\"1\"]').click()")
    time.sleep(0.8)
    subs = c.js('Object.keys(window.__subs)')
    cams = sorted(t for t in subs if t.startswith('/ugv/cam/'))
    check(f'{tag}: back to 1: the small windows stop streaming', cams == ['/ugv/cam/rear/image_raw/compressed']
          and rect(c, '#pip2')[4] == 'none', str(cams))
    errs = c.exceptions()
    check(f'{tag}: no page errors', not errs, ' | '.join(errs)[:500])
    c.close()
    for mode, panel in (('auto', 'open'), ('auto', 'hidden')):
        c = page(w, h, {'mode': mode, 'panel': panel, 'camwin': 3})
        drive(c, mode='AUTO')
        mission(c, state='RUNNING', message='following the road: 515 m to go', progress=PROGRESS)
        time.sleep(0.8)
        c.shot(f'{OUT}/{tag}_camwin3_{mode}_{panel}.png')
        bad = overlaps(c, LAYOUT)
        check(f'{tag}: camera windows 3, {mode}/{panel}: without overlaps', not bad, '; '.join(bad))
        c.close()


def _hcal_state(c):
    return c.js("({ open: !!document.querySelector('#app.hcal-on'), set: document.querySelector('#hc-set').textContent,"
                " state: document.querySelector('#hc-state').textContent, msg: document.querySelector('#hc-msg').textContent,"
                " ring: !!document.querySelector('.hcal-ring svg') })")


def _ring_drag(c, touch, pts):
    """A finger (or the mouse) on the ring at its edge, along the bearings given (deg from north)."""
    import math
    r = rect(c, '.hcal-ring svg')
    cx, cy, rr = r[0] + r[2] / 2, r[1] + r[3] / 2, r[2] / 2 * 0.85
    xy = [(cx + rr * math.sin(math.radians(b)), cy - rr * math.cos(math.radians(b))) for b in pts]
    if touch:
        c.touch('touchStart', [(9, *xy[0])])
        for p in xy[1:]:
            c.touch('touchMove', [(9, *p)])
        c.touch('touchEnd', [])
    else:
        c.mouse('mousePressed', *xy[0])
        for p in xy[1:]:
            c.s('Input.dispatchMouseEvent', type='mouseMoved', x=p[0], y=p[1], button='left')
        c.mouse('mouseReleased', *xy[-1])
    time.sleep(0.3)


def _tap_xy(c, x, y, touch):
    if touch:
        c.touch('touchStart', [(6, x, y)])
        c.touch('touchEnd', [])
    else:
        c.mouse('mousePressed', x, y)
        c.mouse('mouseReleased', x, y)
    time.sleep(0.4)


HCAL_LAYOUT = ['#hcal', '.hcal-ring', '#pip', '#toolbar', '#tape']


def scenario_hcal(tag, w, h, touch):
    """The heading calibration (2026-12-17): required before Start; the amber arrow turned on the ring round the UGV or
    by tapping a spot ahead of it; Calibrate sends the true heading on /ugv/fcu/mag_cal_yaw; the vehicle's heading_cal
    (or, with an older mission node, the console's own check) lets Start go."""
    for panel in ('open', 'hidden'):
        t = f'{tag}/{panel}'
        c = page(w, h, {'mode': 'auto', 'panel': panel}, touch=touch)
        drive(c, mode='AUTO')
        mission(c, state='READY', message='route ready', progress=dict(PROGRESS, remaining_m=None))
        c.js('window.__state.mission.vehicle.speed = 0')          # standing still (moving: Calibrate refuses)
        time.sleep(0.9)
        check(f'{t}: not calibrated: CALIBRATE under the UGV', shown(c, '.hcal-chip.need'))
        wt = c.js("document.querySelector('#warnings').textContent")
        check(f'{t}: not calibrated: a warning says so', 'Heading not calibrated' in wt, wt)
        check(f'{t}: Start marked', c.js("document.querySelector('#act-start').classList.contains('need-cal')"))
        tap(c, '#act-start', touch)
        time.sleep(0.6)
        st = _hcal_state(c)
        cmds = [json.loads(m['data']).get('cmd') for m in pubs(c, '/ugv/mission/command')]
        check(f'{t}: Start refused: the calibration opens, nothing sent, no slide', st['open'] and st['ring'] and 'start' not in cmds
              and not c.js("document.querySelector('#confirm').classList.contains('show')"), (st, cmds))
        check(f'{t}: the arrow starts at the compass (040)', st['set'].startswith('040'), st['set'])
        c.shot(f'{OUT}/{tag}_hcal_{panel}.png')
        bad = overlaps(c, HCAL_LAYOUT)
        check(f'{t}: calibration layout without overlaps', not bad, '; '.join(bad))
        ring, card = rect(c, '.hcal-ring'), rect(c, '#hcal')
        tb = rect(c, '#toolbar')
        check(f'{t}: the ring on the screen, left of the card, under the toolbar', ring[0] >= 0 and ring[1] >= tb[1] + tb[3]
              and ring[1] + ring[3] <= h and ring[0] + ring[2] <= card[0] and card[1] + card[3] <= h + 0.5, (ring, card))
        check(f'{t}: the camera window stays (the front, to match)', shown(c, '#pip') and shown(c, '#videowrap'), rect(c, '#pip'))
        (ux, uy), (rx, ry) = center(c, '.mk-ugv svg'), center(c, '.hcal-ring')
        check(f'{t}: the ring round the UGV', abs(ux - rx) < 2 and abs(uy - ry) < 2, ((ux, uy), (rx, ry)))
        hidden = c.js("['#flytools', '#plan', '#bottom .tgroup', '#maptools', '#stick-l', '#stick-r'].filter(s => { const e = document.querySelector(s);"
                      " return e && getComputedStyle(e).display !== 'none'; })")
        check(f'{t}: the actions, panel, sticks and readouts make room', not hidden, hidden)
        # drag round the ring: east, then on to south
        _ring_drag(c, touch, [80, 85, 90])
        s1 = _hcal_state(c)['set']
        _ring_drag(c, touch, [150, 170, 180])
        s2 = _hcal_state(c)['set']
        check(f'{t}: dragging round the ring turns the arrow (090 E, then 180 S)', s1.startswith('090') and s2.startswith('180'), (s1, s2))
        # a tap on the map straight ahead: north-west of the UGV, outside the ring
        ring = rect(c, '.hcal-ring')
        cx, cy = ring[0] + ring[2] / 2, ring[1] + ring[3] / 2
        d = ring[2] / 2 + 25
        _tap_xy(c, cx - d * 0.7071, cy - d * 0.7071, touch)
        s3 = _hcal_state(c)['set']
        pts = c.js("JSON.parse(localStorage.getItem('ugv.plan') || '[]').length")
        check(f'{t}: a tap on the map points the arrow there (~315), no waypoint', 305 <= int(s3[:3]) <= 325 and pts == 0, (s3, pts))
        tap(c, '.hcfine button[data-d="5"]', touch)
        s4 = int(_hcal_state(c)['set'][:3])
        check(f'{t}: +5 deg', s4 == (int(s3[:3]) + 5) % 360, (s3, s4))
        tap(c, '#hc-apply', touch)
        sent = pubs(c, '/ugv/fcu/mag_cal_yaw')
        check(f'{t}: Calibrate sends the true heading on /ugv/fcu/mag_cal_yaw', sent and sent[0]['data'] == s4, sent)
        time.sleep(0.3)
        check(f'{t}: checking meanwhile', _hcal_state(c)['state'] == 'CHECKING', _hcal_state(c))
        time.sleep(2.0)
        st = _hcal_state(c)
        check(f'{t}: the vehicle says ok: DONE', st['state'] == 'DONE' and 'Calibrated' in st['msg'], st)
        time.sleep(2.8)
        st = _hcal_state(c)
        check(f'{t}: closes by itself; the chip is a small compass; Start unmarked', not st['open'] and not st['ring']
              and shown(c, '.hcal-chip:not(.need)') and not shown(c, '.hcal-chip.need')
              and not c.js("document.querySelector('#act-start').classList.contains('need-cal')"), st)
        check(f'{t}: everything back after it', shown(c, '#flytools') and (panel == 'hidden' or shown(c, '#plan')))
        tap(c, '#act-start', touch)
        time.sleep(0.4)
        check(f'{t}: now Start asks (slide)', c.js("document.querySelector('#confirm').classList.contains('show')")
              and 'Heading calibrated' in c.js("document.querySelector('#cf-text').textContent"))
        slide(c, touch)
        time.sleep(0.5)
        cmds = [json.loads(m['data']).get('cmd') for m in pubs(c, '/ugv/mission/command')]
        check(f'{t}: and starts', 'start' in cmds and c.js('window.__state.mission.state') == 'RUNNING', cmds)
        errs = c.exceptions()
        check(f'{t}: no page errors', not errs, ' | '.join(errs)[:400])
        c.close()
    # the V6X refuses: failed, Start still refused
    c = page(w, h, {'mode': 'auto', 'panel': 'open', 'hcal': 'fail'}, touch=touch)
    drive(c, mode='AUTO')
    mission(c, state='READY', message='route ready')
    c.js('window.__state.mission.vehicle.speed = 0')
    time.sleep(0.8)
    tap(c, '#warnings .act-hcal', touch)
    time.sleep(0.5)
    check(f'{tag}: the warning opens it', _hcal_state(c)['open'])
    tap(c, '#hc-apply', touch)
    time.sleep(1.5)
    st = _hcal_state(c)
    check(f'{tag}: the V6X refuses: FAILED, with its reason', st['state'] == 'FAILED' and 'GPS required' in st['msg']
          and c.js("document.querySelector('#hc-apply span').textContent") == 'Try again', st)
    tap(c, '#hc-cancel', touch)
    tap(c, '#act-start', touch)
    time.sleep(0.5)
    check(f'{tag}: failed: Start still refused (the calibration opens again)', _hcal_state(c)['open']
          and not c.js("document.querySelector('#confirm').classList.contains('show')"))
    # leaving AUTONOMOUS closes it
    tap(c, '#mode button[data-v="teleop"]', touch)
    slide(c, touch)
    time.sleep(0.4)
    st = _hcal_state(c)
    check(f'{tag}: TELEOPERATION closes the calibration', not st['open'] and not st['ring'], st)
    errs = c.exceptions()
    check(f'{tag}: failed case: no page errors', not errs, ' | '.join(errs)[:400])
    c.close()
    # an older mission node: the console checks the heading itself
    c = page(w, h, {'mode': 'auto', 'panel': 'open', 'hcal': 'old'}, touch=touch)
    drive(c, mode='AUTO')
    mission(c, state='READY', message='route ready')
    c.js('window.__state.mission.vehicle.speed = 0')
    time.sleep(0.8)
    check(f'{tag}: older mission node: still required', c.js("document.querySelector('#act-start').classList.contains('need-cal')"))
    if shown(c, '#p-hcal-b'):
        tap(c, '#p-hcal-b', touch)
    else:
        tap(c, '.hcal-chip.need', touch)
    time.sleep(0.5)
    _ring_drag(c, touch, [100, 110, 120])
    tap(c, '#hc-apply', touch)
    time.sleep(2.8)
    st = _hcal_state(c)
    check(f'{tag}: older mission node: the console sees the compass follow: DONE', st['state'] == 'DONE' or not st['open'], st)
    time.sleep(2.6)
    check(f'{tag}: older mission node: Start goes', not c.js("document.querySelector('#act-start').classList.contains('need-cal')")
          and c.js("JSON.parse(localStorage.getItem('ugv.hcal')).state") == 'ok')
    errs = c.exceptions()
    check(f'{tag}: older node: no page errors', not errs, ' | '.join(errs)[:400])
    c.close()


ESTOP_FIT = """(() => { const tb = document.querySelector('#toolbar').getBoundingClientRect(),
  e = document.querySelector('#btn-estop'), b = e.getBoundingClientRect();
  const hit = document.elementFromPoint(b.left + b.width / 2, b.top + b.height / 2);
  return { ok: b.left >= 0 && b.right <= innerWidth && b.right <= tb.right + 0.5 && b.width >= 70 && e.scrollWidth <= e.clientWidth + 1
           && (hit === e || e.contains(hit)), r: Math.round(b.right), vw: innerWidth, w: Math.round(b.width),
           fit: document.querySelector('#toolbar').dataset.fit || '0' }; })()"""


def scenario_estop_fit(tag, w, h, touch):
    """The E-STOP whole on the screen in every mode (2026-12-22: on tablets the toolbar pushed it off the edge)."""
    sizes = [(w, h)] + ([(1024, 700), (1133, 744), (1200, 752), (1333, 800)] if tag == 'tablet' else [])
    for (sw, sh) in sizes:
        for mode in ('teleop', 'auto', 'drone'):
            c = page(sw, sh, {'mode': mode}, touch=touch)
            drive(c, mode='MANUAL' if mode == 'teleop' else 'AUTO')
            time.sleep(0.5)
            d = c.js(ESTOP_FIT)
            check(f'{tag}: {sw}x{sh} {mode}: E-STOP whole on the screen', d['ok'], json.dumps(d))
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
        if run('onedriver'):
            scenario_one_driver(name, w, h, t)
        if run('estop'):
            scenario_estop_sync(name, w, h, t)
        if run('trail'):
            scenario_trail_and_remote(name, w, h, t)
        if run('hcal'):
            scenario_hcal(name, w, h, t)
        if run('settings'):
            scenario_settings(name, w, h, t)
        if run('remote'):
            scenario_remote(name, w, h, t)
        if run('rear'):
            scenario_rear(name, w, h)
        if run('estopfit'):
            scenario_estop_fit(name, w, h, t)

    bad = [r for r in RESULTS if not r[1]]
    print(f'\n{len(RESULTS) - len(bad)}/{len(RESULTS)} passed')
    sys.exit(1 if bad else 0)
