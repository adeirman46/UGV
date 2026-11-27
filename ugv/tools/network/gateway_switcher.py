#!/usr/bin/env python3
"""Starlink <-> 4G: which router the vehicle's default route goes through.

    sudo python3 ugv/tools/network/gateway_switcher.py \
        --gateway starlink=192.168.1.1@enP7s7 --gateway 4g=192.168.8.1@enP7s7 --initial 4g

    # from the GCS (unchanged from the Raspberry Pi):
    echo '{"action": "switch_gateway", "provider": "starlink"}' | nc -u -w1 <dgx> 5005

The Raspberry Pi's gateway_switcher.py, on the DGX that replaces it. Same UDP
port (5005), same JSON command, same behaviour: switch on request, verify the
internet answers through the new route, fall back to the other one if it does
not, and fail over on its own after N failed checks in a row.

What changed, and why:
  * The interface and gateways are ARGUMENTS. The Pi had both routers on eth0;
    the DGX's interface names differ (enP7s7, wlP9s9, enx...), and a script with
    the Pi's names would replace the default route with one that goes nowhere.
  * It runs AS ROOT (a systemd service — see install_gateway_switcher.sh) instead
    of calling `sudo` from inside, which needs a password prompt nobody answers.
  * One lock around switching. The Pi's monitor thread and command thread could
    both switch at once and leave the route at whichever finished last.
  * A manual switch resets the failure count, so the monitor does not undo the
    operator's choice ten seconds later on stale failures.
  * It answers the sender: {"ok": true, "provider": "4g"}. A GCS that ignores
    replies is unaffected.
  * Errors are logged, not swallowed by `except Exception: pass`.
"""

from __future__ import annotations

import argparse
import json
import logging
import os
import socket
import subprocess
import sys
import threading
import time
from dataclasses import dataclass
from typing import Dict

log = logging.getLogger("gateway_switcher")


@dataclass
class Gateway:
    name: str
    ip: str
    dev: str


class Switcher:
    def __init__(self, gateways: Dict[str, Gateway], check_host: str, interval_s: float,
                 fails_to_switch: int, settle_s: float, dry_run: bool = False) -> None:
        self.gateways = gateways
        self.check_host = check_host
        self.interval_s = interval_s
        self.fails_to_switch = fails_to_switch
        self.settle_s = settle_s
        self.dry_run = dry_run
        self.current = ""
        self.fails = 0
        self._lock = threading.Lock()

    def internet_ok(self) -> bool:
        cmd = ["ping", "-c", "2", "-W", "2", self.check_host]
        return subprocess.run(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL).returncode == 0

    def _route(self, gw: Gateway) -> bool:
        cmd = ["ip", "route", "replace", "default", "via", gw.ip, "dev", gw.dev]
        if self.dry_run:
            log.info("[dry run] %s", " ".join(cmd))
            return True
        r = subprocess.run(cmd, capture_output=True, text=True)
        if r.returncode != 0:
            log.error("route via %s (%s on %s) failed: %s", gw.name, gw.ip, gw.dev, r.stderr.strip())
            return False
        return True

    def other(self, name: str) -> str:
        return next((n for n in self.gateways if n != name), name)

    def switch(self, name: str, verify: bool = True) -> bool:
        """Route via `name`; with verify, fall back to the other if the internet
        does not answer through it."""
        if name not in self.gateways:
            log.warning("unknown provider %r (have: %s)", name, ", ".join(self.gateways))
            return False
        with self._lock:
            log.info("switching to %s", name)
            if not self._route(self.gateways[name]):
                return False
            self.current, self.fails = name, 0
            if not verify:
                return True
            time.sleep(self.settle_s)
            if self.internet_ok():
                log.info("internet OK via %s", name)
                return True
            backup = self.other(name)
            log.warning("no internet via %s — falling back to %s", name, backup)
            if self._route(self.gateways[backup]):
                self.current = backup
            return False

    def monitor(self) -> None:
        while True:
            time.sleep(self.interval_s)
            if self.internet_ok():
                self.fails = 0
                continue
            self.fails += 1
            log.warning("internet check failed via %s (%d/%d)", self.current, self.fails, self.fails_to_switch)
            if self.fails >= self.fails_to_switch:
                self.switch(self.other(self.current), verify=False)


def parse_gateway(spec: str) -> Gateway:
    try:
        name, rest = spec.split("=", 1)
        ip, dev = rest.split("@", 1)
    except ValueError:
        raise argparse.ArgumentTypeError(f"expected name=ip@dev, got {spec!r}")
    return Gateway(name.strip(), ip.strip(), dev.strip())


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--gateway", action="append", type=parse_gateway, required=True,
                    help="name=ip@dev, twice: e.g. starlink=192.168.1.1@enP7s7")
    ap.add_argument("--initial", default="4g", help="provider at start (the Pi started on 4g)")
    ap.add_argument("--port", type=int, default=5005)
    ap.add_argument("--check-host", default="8.8.8.8")
    ap.add_argument("--interval", type=float, default=10.0)
    ap.add_argument("--fails", type=int, default=2, help="failed checks in a row before failing over")
    ap.add_argument("--settle", type=float, default=3.0, help="seconds after a switch before verifying")
    ap.add_argument("--dry-run", action="store_true", help="log the ip commands instead of running them")
    args = ap.parse_args()

    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")
    if os.geteuid() != 0 and not args.dry_run:
        log.error("must run as root (it replaces the default route); try --dry-run to test")
        return 1
    gateways = {g.name: g for g in args.gateway}
    if len(gateways) < 2:
        log.error("need two --gateway entries to switch between")
        return 1

    sw = Switcher(gateways, args.check_host, args.interval, args.fails, args.settle, args.dry_run)
    sw.switch(args.initial if args.initial in gateways else next(iter(gateways)), verify=False)
    threading.Thread(target=sw.monitor, name="monitor", daemon=True).start()

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("0.0.0.0", args.port))
    log.info("listening for switch commands on udp %d; providers: %s",
             args.port, ", ".join(f"{g.name}={g.ip}@{g.dev}" for g in gateways.values()))
    while True:
        data, addr = sock.recvfrom(1024)
        try:
            msg = json.loads(data.decode("utf-8").strip())
        except (UnicodeDecodeError, json.JSONDecodeError):
            log.warning("not JSON from %s: %r", addr, data[:80])
            continue
        if not isinstance(msg, dict) or msg.get("action") != "switch_gateway":
            continue
        provider = str(msg.get("provider", ""))
        log.info("GCS %s asks for %s", addr[0], provider)
        # Switching sleeps while it verifies; do it off the receive loop.
        def run(p=provider, a=addr):
            ok = sw.switch(p)
            reply = json.dumps({"ok": ok, "provider": sw.current}).encode()
            try:
                sock.sendto(reply, a)
            except OSError:
                pass
        threading.Thread(target=run, daemon=True).start()


if __name__ == "__main__":
    sys.exit(main())
