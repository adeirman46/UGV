#!/usr/bin/env bash
# Build the operator console into an Android APK.
#
#   ./scripts/setup/android.sh              debug APK into dist/
#   ./scripts/setup/android.sh --install    ...and push it to a USB-attached device
#   ./scripts/setup/android.sh --studio      open the project in Android Studio
#
# ── Why there is no Android Studio in this script ───────────────────────────
#
# An APK is built by Gradle against the Android SDK. Android Studio is an editor
# around exactly that, and it runs the same Gradle wrapper this script calls —
# so the IDE is optional for producing a build and required only for editing
# Java, inspecting layouts, or attaching a debugger. --studio opens it if it is
# installed; nothing here needs it.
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

in_container && die "run this on the host — it needs the Android SDK"

heading "Android console"

# ── Toolchain ───────────────────────────────────────────────────────────────
: "${ANDROID_HOME:=${HOME}/Android/Sdk}"
[ -d "${ANDROID_HOME}" ] || die "no Android SDK at ${ANDROID_HOME}
   Install the command-line tools, then:
     sdkmanager 'platform-tools' 'platforms;android-34' 'build-tools;34.0.0'"
export ANDROID_HOME ANDROID_SDK_ROOT="${ANDROID_HOME}"

# Gradle 8.2 and AGP 8.x refuse anything past JDK 21, and this machine's default
# `java` is 25 — pin it rather than let the build fail on whatever is first in
# PATH today.
for j in /usr/lib/jvm/java-21-openjdk-amd64 /usr/lib/jvm/java-17-openjdk-amd64; do
  [ -d "${j}" ] && { export JAVA_HOME="${j}"; break; }
done
[ -n "${JAVA_HOME:-}" ] || die "need JDK 17 or 21: sudo apt install openjdk-21-jdk"
ok "JDK $(basename "${JAVA_HOME}")  ·  SDK ${ANDROID_HOME}"

command -v npm >/dev/null 2>&1 || die "npm is missing: sudo apt install nodejs npm"

if [ "${STUDIO}" = "1" ]; then
  command -v android-studio >/dev/null 2>&1 || command -v studio >/dev/null 2>&1 \
    || die "Android Studio is not installed. The APK does not need it:
   run this script with no arguments."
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
  command -v adb >/dev/null 2>&1 || die "adb is missing: sudo apt install adb"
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
