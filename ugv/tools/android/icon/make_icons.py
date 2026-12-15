#!/usr/bin/env python3
"""The app's icon and launch screen, from one drawing (ugv_icon.svg), rendered by headless Chrome (no SVG tools here).

    python3 ugv/tools/android/icon/make_icons.py              -> the PNGs in android/app/src/main/res/
    python3 ugv/tools/android/icon/make_icons.py --preview P  -> also a sheet P: the icon as launchers mask it, the splash

Writes, into ugv/tools/android/android/app/src/main/res/ (build_gcs_apk.py copies them into the APK):
  mipmap-*/ic_launcher_foreground.png   the adaptive icon (Android 8+): 108 dp, full bleed, so its own dark ground
                                        covers the white @color/ic_launcher_background; the vehicle inside the 66 dp
                                        circle every launcher shape keeps
  mipmap-*/ic_launcher.png              the older icon (48 dp): the same, in a rounded square
  mipmap-*/ic_launcher_round.png        ... in a circle
  drawable*/splash.png                  the launch screen (the activity's background while the console loads)
Made 2026-12-15 ("ganti logo aplikasi jadi lebih bagus"): it replaced Capacitor's default blue X.
"""

from __future__ import annotations

import argparse
import base64
import io
import os
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
RES = HERE.parent / "android" / "app" / "src" / "main" / "res"
sys.path.insert(0, str(HERE.parent.parent / "gcs" / "test"))
from cdp import Chrome  # noqa: E402  (the console tests' headless Chrome)

DENSITY = {"mdpi": 1.0, "hdpi": 1.5, "xhdpi": 2.0, "xxhdpi": 3.0, "xxxhdpi": 4.0}
SPLASH = {  # file: (width, height) as they were
    "drawable/splash.png": (480, 320),
    "drawable-land-mdpi/splash.png": (480, 320), "drawable-land-hdpi/splash.png": (800, 480),
    "drawable-land-xhdpi/splash.png": (1280, 720), "drawable-land-xxhdpi/splash.png": (1600, 960),
    "drawable-land-xxxhdpi/splash.png": (1920, 1280),
    "drawable-port-mdpi/splash.png": (320, 480), "drawable-port-hdpi/splash.png": (480, 800),
    "drawable-port-xhdpi/splash.png": (720, 1280), "drawable-port-xxhdpi/splash.png": (960, 1600),
    "drawable-port-xxxhdpi/splash.png": (1280, 1920),
}
BG = "#06090e"   # the console's own background


def art(full: bool = True) -> str:
    """The drawing's inside, in a 108 x 108 box: the ground (full) and the mark."""
    svg = (HERE / "ugv_icon.svg").read_text()
    inner = svg[svg.index(">", svg.index("<svg")) + 1:svg.rindex("</svg>")]
    if not full:   # the mark alone: without the ground and its ring
        inner = inner.replace('id="ground"', 'id="ground" display="none"')
    return inner


def page(w: int, h: int, body: str) -> str:
    return (f"<!doctype html><html><head><style>html,body{{margin:0;width:{w}px;height:{h}px;overflow:hidden;"
            f"background:transparent}}svg{{display:block}}</style></head><body>{body}</body></html>")


def icon_svg(px: int, shape: str) -> str:
    """shape: full (the adaptive foreground, 108 dp), square (the older icon: rounded), round."""
    if shape == "full":
        return f'<svg xmlns="http://www.w3.org/2000/svg" width="{px}" height="{px}" viewBox="0 0 108 108">{art()}</svg>'
    # the older icons: what a launcher shows of the adaptive one (its middle 80 dp), filling a rounded square / circle
    clip = ('<rect x="5" y="5" width="98" height="98" rx="23"/>' if shape == "square"
            else '<circle cx="54" cy="54" r="49"/>')
    return (f'<svg xmlns="http://www.w3.org/2000/svg" width="{px}" height="{px}" viewBox="0 0 108 108">'
            f'<defs><clipPath id="c">{clip}</clipPath></defs><g clip-path="url(#c)">'
            f'<g transform="translate(54 54) scale(1.22) translate(-54 -54)">{art()}</g></g></svg>')


def splash_svg(w: int, h: int) -> str:
    s = min(w, h)
    mark = 0.42 * s                     # the mark's box
    x, y = (w - mark) / 2, h * 0.44 - mark / 2
    t1, t2 = 0.062 * s, 0.026 * s       # the wordmark, its second line
    ty = y + mark * 0.98
    return (f'<svg xmlns="http://www.w3.org/2000/svg" width="{w}" height="{h}" viewBox="0 0 {w} {h}">'
            f'<defs><radialGradient id="sg" cx="50%" cy="42%" r="60%"><stop offset="0" stop-color="#0e2433"/>'
            f'<stop offset="1" stop-color="{BG}"/></radialGradient></defs>'
            f'<rect width="{w}" height="{h}" fill="url(#sg)"/>'
            f'<svg x="{x:.1f}" y="{y:.1f}" width="{mark:.1f}" height="{mark:.1f}" viewBox="14 14 80 80">{art(False)}</svg>'
            f'<text x="{w / 2:.1f}" y="{ty + t1:.1f}" text-anchor="middle" font-family="Ubuntu Sans, Roboto, sans-serif" '
            f'font-weight="800" font-size="{t1:.1f}" letter-spacing="{0.24 * t1:.1f}" fill="#eef4ff">PINDAD UGV</text>'
            f'<text x="{w / 2:.1f}" y="{ty + t1 + 2.1 * t2:.1f}" text-anchor="middle" '
            f'font-family="Ubuntu Sans, Roboto, sans-serif" font-weight="700" font-size="{t2:.1f}" '
            f'letter-spacing="{0.42 * t2:.1f}" fill="#2ee6a6">GROUND CONTROL</text></svg>')


class Renderer:
    def __init__(self) -> None:
        self.c = Chrome(400, 400)
        self.c.s("Emulation.setDefaultBackgroundColorOverride", color={"r": 0, "g": 0, "b": 0, "a": 0})
        self.tmp = tempfile.mkdtemp(prefix="ugv_icon_")

    def png(self, w: int, h: int, svg: str) -> bytes:
        f = os.path.join(self.tmp, "p.html")
        with open(f, "w") as fh:
            fh.write(page(w, h, svg))
        self.c.s("Emulation.setDeviceMetricsOverride", width=w, height=h, deviceScaleFactor=1, mobile=False)
        self.c.goto("file://" + f)
        d = self.c.s("Page.captureScreenshot", format="png", clip={"x": 0, "y": 0, "width": w, "height": h, "scale": 1},
                     captureBeyondViewport=True)["data"]
        return base64.b64decode(d)

    def close(self) -> None:
        self.c.close()


def small(png: bytes, colors: int = 0) -> bytes:
    """The same picture in fewer bytes: a smooth gradient is hard on PNG (the splash was 0.9 MB): a 256-colour
    palette, dithered, keeps it the same to the eye. Unchanged without Pillow."""
    try:
        from PIL import Image
    except ImportError:
        return png
    im = Image.open(io.BytesIO(png))
    if colors:
        im = im.convert("RGB").quantize(colors=colors, method=Image.Quantize.MEDIANCUT, dither=Image.Dither.FLOYDSTEINBERG)
    out = io.BytesIO()
    im.save(out, "PNG", optimize=True)
    return out.getvalue() if len(out.getvalue()) < len(png) else png


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--res", type=Path, default=RES)
    ap.add_argument("--preview", type=Path, help="also write a preview sheet here")
    a = ap.parse_args()
    r = Renderer()
    out = {}
    try:
        for d, k in DENSITY.items():
            out[f"mipmap-{d}/ic_launcher_foreground.png"] = r.png(round(108 * k), round(108 * k), icon_svg(round(108 * k), "full"))
            out[f"mipmap-{d}/ic_launcher.png"] = r.png(round(48 * k), round(48 * k), icon_svg(round(48 * k), "square"))
            out[f"mipmap-{d}/ic_launcher_round.png"] = r.png(round(48 * k), round(48 * k), icon_svg(round(48 * k), "round"))
        for name, (w, h) in SPLASH.items():
            out[name] = small(r.png(w, h, splash_svg(w, h)), colors=256)
        if a.preview:
            fg = base64.b64encode(out["mipmap-xxxhdpi/ic_launcher_foreground.png"]).decode()
            sq = base64.b64encode(out["mipmap-xxxhdpi/ic_launcher.png"]).decode()
            sp = base64.b64encode(out["drawable-land-xhdpi/splash.png"]).decode()
            pp = base64.b64encode(out["drawable-port-xhdpi/splash.png"]).decode()
            masks = "".join(
                f'<div style="width:{s}px;height:{s}px;border-radius:{rad};overflow:hidden;margin:6px;display:inline-block;'
                f'background:url(data:image/png;base64,{fg}) center/{s * 1.5}px">'
                f'</div>' for s, rad in ((144, "50%"), (144, "30%"), (96, "50%"), (64, "22%"), (48, "50%"), (32, "50%")))
            sheet = (f'<div style="background:#ddd;padding:10px;font:12px sans-serif">'
                     f'<img src="data:image/png;base64,{fg}" width="216" style="vertical-align:top;margin:6px">'
                     f'<img src="data:image/png;base64,{sq}" width="96" style="vertical-align:top;margin:6px">{masks}'
                     f'<div style="background:#2b2b2b;padding:6px;margin-top:6px">{masks}</div>'
                     f'<img src="data:image/png;base64,{sp}" width="560" style="margin:6px">'
                     f'<img src="data:image/png;base64,{pp}" width="180" style="margin:6px;vertical-align:top"></div>')
            a.preview.write_bytes(r.png(1000, 760, sheet))
    finally:
        r.close()
    for name, data in out.items():
        data = small(data)
        p = a.res / name
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_bytes(data)
    print(f"{len(out)} PNGs -> {a.res}" + (f"; preview {a.preview}" if a.preview else ""))
    return 0


if __name__ == "__main__":
    sys.exit(main())
