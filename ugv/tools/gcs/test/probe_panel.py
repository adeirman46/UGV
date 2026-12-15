"""The mission panel at phone sizes (and a tablet's): nothing wider than it, and Start mission in view without
scrolling, before and during a mission, with the sticks on and off.

    python3 ugv/tools/gcs/test/probe_panel.py
"""
import os
import sys
import time
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import run_tests as run  # noqa: E402

SIZES = [(873, 394), (923, 415), (800, 360), (760, 360), (851, 393), (1280, 800)]
for w, h in SIZES:
    for state in ('RUNNING', 'READY'):
        for sticks in (True, False):
            c = run.page(w, h, {'mode': 'auto', 'panel': 'open'})
            if not sticks:
                c.js("localStorage.setItem('ugv.sticks', 'false'); location.reload()")
                time.sleep(1.2)
            run.drive(c, mode='AUTO')
            run.mission(c, state=state, message='following the road: 515 m to go', progress=run.PROGRESS)
            time.sleep(0.6)
            m = c.js("""(() => { const p = document.querySelector('#plan'), r = p.getBoundingClientRect(),
                       b = document.querySelector('#p-start').getBoundingClientRect();
                       return {sw: p.scrollWidth, cw: p.clientWidth, sh: p.scrollHeight, ch: p.clientHeight,
                               btn: b.bottom, bottom: r.bottom}; })()""")
            tag = f'{w}x{h} {state} sticks {"on" if sticks else "off"}'
            run.check(f'{tag}: the panel no wider than itself', m['sw'] <= m['cw'] + 1, str(m))
            run.check(f'{tag}: Start mission in view without scrolling', m['btn'] <= m['bottom'] + 0.5, str(m))
            c.close()
sys.exit(1 if any(not ok for _, ok, _ in run.RESULTS) else 0)
