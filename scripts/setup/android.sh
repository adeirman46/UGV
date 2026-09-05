#!/usr/bin/env bash
# Build the operator console into an Android APK.
#
#   ./scripts/setup/android.sh              debug APK into dist/
#   ./scripts/setup/android.sh --install    ...and push it to a USB-attached device
#   ./scripts/setup/android.sh --studio      open the project in Android Studio
#
# Everything runs in the ugv:android container: a JDK, Node and the Android SDK,
# none of which is installed on this machine. Moving to another laptop, or to
# the Jetson, is `docker compose build android` and nothing else.
#
# ── Why there is no Android Studio in this script ───────────────────────────
#
# An APK is built by Gradle against the Android SDK. Android Studio is an editor
# around exactly that, and it runs the same Gradle wrapper this script calls —
# so the IDE is optional for producing a build and required only for editing
# Java, inspecting layouts, or attaching a debugger. --studio opens a host
# installation if there is one; the build itself never needs it.
#
# ── Why the app is a WebView and not native Java ────────────────────────────
#
# The console is the same React app served by scripts/run/tablet.sh, bundled
# into the APK by Capacitor. One codebase, one set of bugs, and editing app.js
# fixes the phone, the tablet and the browser at once. A native rewrite would
# have to re-implement rosbridge's protocol, a Leaflet map and a touch joystick
# for no behaviour the WebView does not already give.
#
# The APK's advantage over the browser is real, though: the web assets ship
# inside it, so the vehicle only has to run rosbridge — no HTTP server, and
# nothing to load before the operator can see the camera.
set -euo pipefail

_ugv_lib="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)/lib/common.sh"
# shellcheck source=../lib/common.sh
source "${_ugv_lib}" || { echo "ugv: cannot load ${_ugv_lib}" >&2; exit 1; }

PROJ="${UGV_REPO}/ugv/tools/android"
APK_OUT="${UGV_REPO}/dist/ugv-console-debug.apk"
INSTALL=0; STUDIO=0

while [ $# -gt 0 ]; do
  case "${1}" in
    --install) INSTALL=1 ;;
    --studio)  STUDIO=1 ;;
    -h|--help) sed -n '2,28p' "${BASH_SOURCE[0]}" | sed 's/^# \?//'; exit 0 ;;
    *) die "unknown option: ${1}" ;;
  esac
  shift
done

# ── Into the container ──────────────────────────────────────────────────────
# --studio is the exception: an IDE has to run on the host, where the display is.
if ! in_container && [ "${STUDIO}" != "1" ]; then
  command -v docker >/dev/null 2>&1 || die "docker is not installed"
  heading "Android console"
  docker image inspect ugv:android >/dev/null 2>&1 || {
    step "building ugv:android — first time only, a few minutes"
    ( cd "${UGV_REPO}/docker" && docker compose build android ) \
      || die "could not build ugv:android"
  }
  exec docker compose -f "${UGV_REPO}/docker/docker-compose.yml" run --rm \
       -e HOST_UID="$(id -u)" -e HOST_GID="$(id -g)" \
       android bash /workspace/ugv/scripts/setup/android.sh "$@"
fi

heading "Android console"

# ── Toolchain ───────────────────────────────────────────────────────────────
# Baked into the image, and pinned there: AGP 8.x runs on JDK 17 or 21 and
# refuses anything newer, which is a live trap on a desktop where `java` is
# whatever was installed last.
: "${ANDROID_HOME:=/opt/android-sdk}"
[ -d "${ANDROID_HOME}" ] || die "no Android SDK at ${ANDROID_HOME} — rebuild the image:
     cd docker && docker compose build android"
export ANDROID_HOME ANDROID_SDK_ROOT="${ANDROID_HOME}"
ok "JDK $(java -version 2>&1 | head -1 | grep -oE '"[^"]+"' | tr -d '"')  ·  SDK ${ANDROID_HOME}"

command -v npm >/dev/null 2>&1 || die "npm is missing from the image"

if [ "${STUDIO}" = "1" ]; then
  command -v android-studio >/dev/null 2>&1 || command -v studio >/dev/null 2>&1 \
    || die "Android Studio is not installed on this machine. The APK does not
   need it — run this script with no arguments and it builds in Docker."
  exec sh -c "android-studio '${PROJ}/android' >/dev/null 2>&1 &"
fi

# ── Build ───────────────────────────────────────────────────────────────────
cd "${PROJ}"
[ -d node_modules ] && ok "capacitor present" || {
  step "installing capacitor"
  npm install --no-audit --no-fund >/dev/null 2>&1 || die "npm install failed"
}

echo "sdk.dir=${ANDROID_HOME}" > android/local.properties

# Copy the web app in. This is the step people forget: editing app.js and going
# straight to gradle builds an APK containing the PREVIOUS version, silently.
step "syncing the web app"
npx cap sync android >/dev/null 2>&1 || die "cap sync failed"

step "gradle assembleDebug — the first run downloads gradle, give it a while"
( cd android && ./gradlew assembleDebug --no-daemon -q ) \
  || die "the build failed. Rerun without -q for the reason:
   cd ${PROJ}/android && ./gradlew assembleDebug --no-daemon"

mkdir -p "${UGV_REPO}/dist"
cp android/app/build/outputs/apk/debug/app-debug.apk "${APK_OUT}"
ok "${APK_OUT#"${UGV_REPO}/"}  ($(du -h "${APK_OUT}" | cut -f1))"

# ── Install ─────────────────────────────────────────────────────────────────
if [ "${INSTALL}" = "1" ]; then
  command -v adb >/dev/null 2>&1 || die "adb is missing from the image"
  if [ -z "$(adb devices | tail -n +2 | grep -w device || true)" ]; then
    die "no device. Enable USB debugging on the tablet and accept the prompt."
  fi
  step "installing"
  adb install -r "${APK_OUT}" 2>&1 | tail -2 | sed 's/^/     /'
fi

echo
step "on the tablet or phone: allow 'install unknown apps', then open it and"
step "enter the vehicle's Tailscale address — the APK carries the whole UI, so"
step "the vehicle only needs rosbridge:  ./scripts/run/satellite.sh"
