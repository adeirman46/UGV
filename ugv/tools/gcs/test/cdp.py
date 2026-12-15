"""Headless Chrome over --remote-debugging-pipe (no websocket library needed), for the GCS page tests."""
import base64
import json
import os
import subprocess
import tempfile
import time


class Chrome:
    def __init__(self, width=923, height=415, touch=False, mobile=False):
        r1, w1 = os.pipe()   # we write -> chrome fd 3
        r2, w2 = os.pipe()   # chrome fd 4 -> we read
        self.profile = tempfile.mkdtemp(prefix='gcs_chrome_')
        args = ['google-chrome', '--headless=new', '--remote-debugging-pipe', '--no-first-run', '--no-default-browser-check',
                f'--user-data-dir={self.profile}', '--disable-gpu', '--allow-file-access-from-files',
                '--autoplay-policy=no-user-gesture-required', f'--window-size={width},{height}', 'about:blank']

        def fds():
            os.dup2(r1, 3)
            os.dup2(w2, 4)
        self.proc = subprocess.Popen(args, pass_fds=(3, 4), preexec_fn=fds, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        # pass_fds keeps 3, 4 open in the child after preexec dup2
        os.close(r1)
        os.close(w2)
        self.w, self.r = w1, r2
        self.buf = b''
        self.n = 0
        self.events = []
        tid = self.call('Target.createTarget', url='about:blank')['targetId']
        self.sid = self.call('Target.attachToTarget', targetId=tid, flatten=True)['sessionId']
        self.width, self.height = width, height
        self.s('Page.enable')
        self.s('Runtime.enable')
        self.s('Emulation.setDeviceMetricsOverride', width=width, height=height, deviceScaleFactor=1, mobile=mobile)
        if touch:
            self.s('Emulation.setTouchEmulationEnabled', enabled=True, maxTouchPoints=5)

    def _send(self, msg):
        os.write(self.w, json.dumps(msg).encode() + b'\0')

    def _read(self):
        while b'\0' not in self.buf:
            chunk = os.read(self.r, 1 << 20)
            if not chunk:
                raise RuntimeError('chrome closed the pipe')
            self.buf += chunk
        msg, self.buf = self.buf.split(b'\0', 1)
        return json.loads(msg)

    def call(self, method, session=None, **params):
        self.n += 1
        mid = self.n
        m = {'id': mid, 'method': method, 'params': params}
        if session:
            m['sessionId'] = session
        self._send(m)
        while True:
            r = self._read()
            if r.get('id') == mid:
                if 'error' in r:
                    raise RuntimeError(f"{method}: {r['error']}")
                return r.get('result', {})
            self.events.append(r)

    def s(self, method, **params):
        return self.call(method, session=self.sid, **params)

    def js(self, expr):
        r = self.s('Runtime.evaluate', expression=expr, returnByValue=True, awaitPromise=True)
        if 'exceptionDetails' in r:
            raise RuntimeError(json.dumps(r['exceptionDetails'])[:600])
        return r['result'].get('value')

    def exceptions(self):
        out = []
        for e in self.events:
            if e.get('method') == 'Runtime.exceptionThrown':
                d = e['params']['exceptionDetails']
                out.append((d.get('exception', {}).get('description') or d.get('text'))[:400])
            if e.get('method') == 'Runtime.consoleAPICalled' and e['params'].get('type') == 'error':
                out.append('console.error: ' + ' '.join(str(a.get('value', a.get('description', ''))) for a in e['params']['args'])[:300])
        return out

    def goto(self, url, init_js=''):
        if init_js:
            self.s('Page.addScriptToEvaluateOnNewDocument', source=init_js)
        self.s('Page.navigate', url=url)
        t = time.time()
        while time.time() - t < 10:
            if self.js('document.readyState') == 'complete':
                break
            time.sleep(0.1)

    def shot(self, path):
        d = self.s('Page.captureScreenshot', format='png')['data']
        with open(path, 'wb') as f:
            f.write(base64.b64decode(d))

    def touch(self, kind, points):
        """kind: touchStart / touchMove / touchEnd; points: [(id, x, y)] = every finger down after this event."""
        tp = [{'x': x, 'y': y, 'id': i, 'radiusX': 4, 'radiusY': 4, 'force': 1} for i, x, y in points]
        self.s('Input.dispatchTouchEvent', type=kind, touchPoints=tp)

    def mouse(self, kind, x, y):
        self.s('Input.dispatchMouseEvent', type=kind, x=x, y=y, button='left', clickCount=1)

    def sleep(self, s):
        # keep draining events while waiting
        time.sleep(s)

    def close(self):
        try:
            self.call('Browser.close')
        except Exception:  # noqa: BLE001
            pass
        self.proc.wait(timeout=10)
