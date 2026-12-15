# The console, as an APK

**The operator console (`ugv/tools/gcs/web`) is `dist/pindad_ugv_gcs.apk`**, built on the DGX without an Android
SDK: `python3 ugv/tools/android/build_gcs_apk.py` (the Android part of the APK below with the console's page in
it, zip-aligned and v2-signed in Python; the script's docstring says why and how). Installing it: the top-level
README, "The console on a phone (APK)". Its icon and launch screen (a tracked UGV, its LiDAR and radio, on the
console's dark blue) are drawn once, [`icon/ugv_icon.svg`](icon/ugv_icon.svg), and rendered into
`android/app/src/main/res/` by `python3 ugv/tools/android/icon/make_icons.py` (headless Chrome; `--preview FILE`
shows them as launchers mask them); the APK build takes them from there. What follows is the older tablet app, which is also that APK's Android
part.

`dist/pindad_ugv_v1.apk` is committed — 3.8 MB, `id.pindad.ugv.console`,
`minSdk` 22, so Android 5.1 and up. Install it and it works; nothing here has to
be built to use the vehicle.

## Rebuilding it

Only needed after editing `ugv/tools/tablet/`. Everything runs in `ugv:android`
— a JDK, Node and the Android SDK — so no toolchain is installed on the machine.

```bash
cd docker && docker compose build android          # once
docker compose run --rm \
  -e HOST_UID=$(id -u) -e HOST_GID=$(id -g) android \
  bash -lc 'cd /workspace/ugv/ugv/tools/android \
    && npm install --no-audit --no-fund \
    && npx cap sync android \
    && cd android && ./gradlew assembleDebug'
cp android/app/build/outputs/apk/debug/app-debug.apk ../../../dist/pindad_ugv_v1.apk
```

`cap sync` before gradle is not optional. Skipping it builds an APK containing
the **previous** `app.js`, silently — the hardest kind of bug to see, because
everything succeeds.

## Three settings that matter

They are in `android/app/src/main/AndroidManifest.xml` and `MainActivity.java`,
and they are the difference between an APK that works in a field and one that
works on a desk.

| | |
|---|---|
| `usesCleartextTraffic` | rosbridge speaks `ws://`, and no certificate exists for a `100.x` address — the mesh is the encryption, WireGuard end to end. Without this Android blocks the socket silently. |
| `FLAG_KEEP_SCREEN_ON` | Android's display timeout does not care that a vehicle is moving. |
| `sensorLandscape` | Rotating mid-manoeuvre moves the joystick out from under the operator's thumb. |

## Why a WebView and not native Java

The APK wraps `ugv/tools/tablet/` — the same React app the browser gets. One
codebase for browser, tablet and phone; a fix lands in all three. A native
rewrite would have to reimplement rosbridge's protocol, a Leaflet map and a
touch joystick to arrive back where the WebView already is.

What the APK does buy is real: the assets ship inside it, so the vehicle runs
`rosbridge` alone — nothing to load before the operator can see the camera.
