#!/usr/bin/env bash
# Remap the container user to the host's uid, then drop to it.
#
# Without this the APK, node_modules and every Gradle output land in the
# bind-mounted repo owned by root, and the next thing you do on the host — git
# add, an editor save — fails on files you cannot write.
set -e

UGV_USER="${UGV_USER:-ugv}"

if [ "$(id -u)" = "0" ] && [ -n "${HOST_UID:-}" ] && [ "${HOST_UID}" != "0" ]; then
  current_uid="$(id -u "${UGV_USER}" 2>/dev/null || echo "")"
  if [ "${current_uid}" != "${HOST_UID}" ]; then
    groupmod -o -g "${HOST_GID:-${HOST_UID}}" "${UGV_USER}" 2>/dev/null || true
    usermod  -o -u "${HOST_UID}" "${UGV_USER}" 2>/dev/null || true
    chown -R "${HOST_UID}:${HOST_GID:-${HOST_UID}}" "/home/${UGV_USER}" 2>/dev/null || true
  fi

  # The caches, EVERY time — not only when the uid changed.
  #
  # Docker creates an empty named volume owned by root, and mounting one over a
  # path the image already owns replaces that ownership. When HOST_UID happens
  # to equal the image's own 1000 the branch above never runs, so the volumes
  # stay root's and npm refuses to use its cache at all. Cheap when they are
  # already correct, and the alternative is a build that fails only on the
  # machines whose uid matches.
  for d in "${GRADLE_USER_HOME:-/opt/gradle}" "/home/${UGV_USER}/.npm" "/home/${UGV_USER}/.android"; do
    [ -d "${d}" ] || mkdir -p "${d}" 2>/dev/null || true
    chown "${HOST_UID}:${HOST_GID:-${HOST_UID}}" "${d}" 2>/dev/null || true
    # -R only when the top-level owner was wrong: recursing a warm Gradle cache
    # on every run costs seconds for nothing.
    [ "$(stat -c '%u' "${d}" 2>/dev/null)" = "${HOST_UID}" ] \
      || chown -R "${HOST_UID}:${HOST_GID:-${HOST_UID}}" "${d}" 2>/dev/null || true
  done

  exec gosu "${UGV_USER}" "$@"
fi

exec "$@"
