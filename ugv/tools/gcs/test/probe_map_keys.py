"""A finger dragged over the big map pans it (Leaflet), with #app at touch-action: none; arrow keys in autonomous
pan the map and do not take over; a desktop mouse click still works on the buttons."""
import os
import sys
import time
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import run_tests as run  # noqa: E402

c = run.page(923, 415, {'mode': 'auto', 'panel': 'hidden'})
run.drive(c, mode='AUTO')
time.sleep(0.5)
v0 = c.js("localStorage.getItem('ugv.view')")
c.touch('touchStart', [(0, 450, 200)])
for k in range(1, 11):
    c.touch('touchMove', [(0, 450 - 12 * k, 200 + 6 * k)])
    time.sleep(0.02)
c.touch('touchEnd', [])
time.sleep(0.6)
v1 = c.js("localStorage.getItem('ugv.view')")
run.check('a finger drag pans the map', v0 != v1, f'{v0} -> {v1}')
# arrow keys in autonomous: no takeover
for code in ('ArrowUp', 'ArrowLeft'):
    c.s('Input.dispatchKeyEvent', type='rawKeyDown', code=code, key=code, windowsVirtualKeyCode=38 if code == 'ArrowUp' else 37)
    time.sleep(0.1)
    c.s('Input.dispatchKeyEvent', type='keyUp', code=code, key=code, windowsVirtualKeyCode=38 if code == 'ArrowUp' else 37)
time.sleep(0.4)
run.check('arrow keys in autonomous do not take over', not run.pubs(c, '/ugv/drive/mode'))
c.s('Input.dispatchKeyEvent', type='rawKeyDown', code='KeyW', key='w', windowsVirtualKeyCode=87)
time.sleep(0.4)
c.s('Input.dispatchKeyEvent', type='keyUp', code='KeyW', key='w', windowsVirtualKeyCode=87)
run.check('W in autonomous takes over', [m['data'] for m in run.pubs(c, '/ugv/drive/mode')] == ['MANUAL'])
c.close()
# the desktop: a mouse click on a camera button and the settings still work
c = run.page(1280, 720, {'mode': 'teleop'}, touch=False)
run.drive(c, mode='MANUAL')
time.sleep(0.4)
x, y = run.center(c, '#camtools button[data-v=zoom]')
c.mouse('mousePressed', x, y)
c.mouse('mouseReleased', x, y)
time.sleep(0.4)
run.check('desktop: a mouse click works (once)', c.js("JSON.parse(localStorage.getItem('ugv.cam'))") == 'zoom')
x, y = run.center(c, '#btn-estop')
c.mouse('mousePressed', x, y)
c.mouse('mouseReleased', x, y)
time.sleep(0.3)
run.check('desktop: E-STOP on a click, on (not straight to the release)', c.js("document.querySelector('#btn-estop').classList.contains('on') && !document.querySelector('#confirm').classList.contains('show')"))
errs = c.exceptions()
run.check('no page errors', not errs, ' | '.join(errs)[:300])
c.close()
sys.exit(1 if any(not ok for _, ok, _ in run.RESULTS) else 0)
