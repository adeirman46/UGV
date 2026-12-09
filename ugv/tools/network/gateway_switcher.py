#!/usr/bin/env python3
"""Starlink <-> 4G: which modem the vehicle's internet goes through, switched from the console.

    sudo python3 ugv/tools/network/gateway_switcher.py --dev eth0            # the Raspberry Pi's layout
    sudo python3 ugv/tools/network/gateway_switcher.py --dev enP7s7          # the same, on the DGX's port
    python3 ugv/tools/network/gateway_switcher.py --dev enP7s7 --dry-run     # says what it would do, does nothing
    sudo ./scripts/setup/machine/gateway_switcher.sh --dev enP7s7            # as a service, from boot

    python3 ugv/tools/network/gateway_switcher.py --ask status               # ask a running one (any user)
    python3 ugv/tools/network/gateway_switcher.py --ask 4g --host 100.x.y.z  # switch it, from elsewhere

    python3 ugv/tools/network/gateway_switcher.py --wifi wlP9s9              # Wi-Fi: the DGX's radio joins
                                                                             # Starlink's or the 4G router's

Wi-Fi mode (Dec 9 2026, the DGX): Starlink and the 4G router (Tselhome) are two Wi-Fi networks, and the DGX's
one radio is on one of them at a time. The providers are NetworkManager profiles (--starlink-wifi UGV,
--4g-wifi Tselhome-1837: their passwords and addresses live there, not here) and a switch is NetworkManager
joining the other one. Differences from the wired mode:
  * No root: nmcli, with the NetworkManager rights of a local session (or root, as the service).
  * The answer goes out BEFORE the switch: the switch drops the Wi-Fi the console may be talking over (Tailscale
    is back a few seconds after). Then the switch, on its own thread; status shows it as "switching".
  * Only the network in use can be checked for internet. The other one is "in range" or not (the last Wi-Fi
    scan), its health unknown (null). Failover: the one in use down for --fails checks and the other in range.
    No automatic return to Starlink: finding out whether it is back means leaving the 4G that works.
  * If NetworkManager joins something else by itself (a phone's hotspot, after both dropped), it says so and
    goes back to Starlink, then 4G, every --rejoin seconds.

The console (ugv/tools/gcs) and the Android app send the same UDP 5005 JSON the Pi's switcher took:
    {"action": "switch_gateway", "provider": "starlink" | "4g"}      and, new:  {"action": "status"}
and every message gets the state back, to whoever sent it:
    {"ok": true, "provider": "4g", "manual": true, "health": {"starlink": false, "4g": true}, ...}
The same over HTTP on --http-port (5006), for a page with no UDP (the phone's APK, a browser), CORS open:
    GET /status      POST /switch?provider=4g      (the same JSON back)

The network (TP-Link TL-SG108E, one cable to this machine):
    starlink    VLAN 10, untagged   <dev>        this machine 192.168.1.150/24, router 192.168.1.1
    4g (Orbit)  VLAN 20, tagged     <dev>.20     this machine 192.168.8.150/24, router 192.168.8.1
    IP cameras  192.168.8.161 / .162 / .163 sit on VLAN 10 although their addresses look like the Orbit's:
                a /32 route each, through <dev>, keeps them off the 4G VLAN

What it does (the Pi's gateway_switcher.py, Dec 2026):
  at start    the VLAN interface, the two addresses and the camera routes; rp_filter off (replies
              come back on either VLAN); NetworkManager told not to add default routes on them;
              which devices answer on the switch; then Starlink (--initial)
  a switch    the default route via that modem, metric 5, from that VLAN's address; DNS fixed to
              1.1.1.1 / 8.8.8.8, not the modem's own
  every 3 s   is the internet there through the route in use? (TCP to 1.1.1.1:53, 8.8.8.8:53,
              1.1.1.1:80 bound to that interface; ping if those fail). 2 failures in a row: the
              other one. Back to Starlink after 3 good checks of it, unless the operator chose 4G:
              a 4G chosen by hand stays until the operator changes it.

What is different from the Pi's file, and why:
  * The interface is an argument (--dev). The DGX's port is enP7s7, not eth0, and a default route
    through an interface that is not there takes the machine off the network.
  * Each modem has a routing table of its own (150 / 151), used only by sockets bound to its
    interface (`ip rule ... oif <dev>`): the health checks. Without it a check bound to eth0 has
    no route while the default goes through 4G, the kernel treats 1.1.1.1 as on-link and ARPs for
    it, and Starlink never looks healthy again: the return to it never happened.
  * It does not fail over to a modem whose own last check failed too: flipping between two dead
    ones every few seconds helps nobody.
  * Only default routes on these two interfaces are replaced, plus any that outranks metric 5.
    The Pi deleted every default route, which on the DGX includes the Wi-Fi it is reached over.
  * rp_filter written under /proc/sys: `sysctl -w net.ipv4.conf.eth0.20.rp_filter` reads the
    VLAN's dot as a separator and fails.
  * With systemd-resolved (Ubuntu, the DGX), DNS is set through resolvectl, on the interface in
    use; writing /etc/resolv.conf over its link would break name lookups of the machine itself.
  * Runs as root (a systemd unit) instead of calling sudo inside, which waits on a password.
  * One lock around switching and its decisions, so the monitor cannot undo a switch the operator
    made while it was checking.
  * It answers, and says what failed instead of `except Exception: pass`.
"""

from __future__ import annotations

import argparse
import ipaddress
import json
import logging
import os
import shutil
import socket
import subprocess
import sys
import threading
import time
from dataclasses import dataclass

log = logging.getLogger("gateway_switcher")

SO_BINDTODEVICE = getattr(socket, "SO_BINDTODEVICE", 25)
PROBES = (("1.1.1.1", 53), ("8.8.8.8", 53), ("1.1.1.1", 80))
PINGS = ("1.1.1.1", "8.8.8.8")
ACTIVE_METRIC = 5
CHECK_TABLE = 150            # + the modem's index: the routes its health checks use (150 Starlink, 151 4G)
CHECK_RULE = 1150            # ip rule priority, same index


@dataclass
class Gateway:
    name: str
    router: str
    dev: str
    address: str             # this machine on that VLAN, CIDR
    index: int

    @property
    def table(self) -> int:
        return CHECK_TABLE + self.index

    @property
    def src(self) -> str:
        return self.address.split("/")[0]

    @property
    def network(self) -> ipaddress.IPv4Network:
        return ipaddress.ip_interface(self.address).network


class Net:
    """The commands. With dry_run the ones that change something are logged instead; reads still run."""

    def __init__(self, dry_run: bool) -> None:
        self.dry_run = dry_run

    @staticmethod
    def read(*cmd: str) -> subprocess.CompletedProcess:
        try:
            return subprocess.run(cmd, capture_output=True, text=True, timeout=10)
        except (OSError, subprocess.TimeoutExpired) as e:
            return subprocess.CompletedProcess(cmd, 127, "", str(e))

    def change(self, *cmd: str, quiet: bool = False) -> bool:
        if self.dry_run:
            log.info("[dry run] %s", " ".join(cmd))
            return True
        r = self.read(*cmd)
        if r.returncode != 0 and not quiet:
            log.warning("%s: %s", " ".join(cmd), (r.stderr or r.stdout).strip())
        return r.returncode == 0

    def write(self, path: str, text: str) -> bool:
        if self.dry_run:
            log.info("[dry run] %r > %s", text, path)
            return True
        try:
            with open(path, "w") as f:
                f.write(text)
            return True
        except OSError as e:
            log.warning("%s: %s", path, e)
            return False


class Switcher:
    def __init__(self, net: Net, gateways: dict[str, Gateway], primary: str, cctv: list[str],
                 dns: list[str], interval_s: float, fails: int, recover: int, timeout_s: float) -> None:
        self.net, self.gw, self.primary = net, gateways, primary
        self.cctv, self.dns = cctv, dns
        self.interval_s, self.fails_to_switch, self.recover_to_return = interval_s, fails, recover
        self.timeout_s = timeout_s
        self.current = ""
        self.manual = False                 # the operator chose a backup: no automatic return
        self.health: dict[str, bool | None] = {n: None for n in gateways}
        self.checked: dict[str, float] = {n: 0.0 for n in gateways}
        self.event, self.since = "", time.monotonic()
        self._lock = threading.RLock()
        self._stop = threading.Event()

    def other(self, name: str) -> str:
        return next((n for n in self.gw if n != name), name)

    # ── at start ────────────────────────────────────────────────────────────
    def setup(self) -> None:
        devs = list(dict.fromkeys(g.dev for g in self.gw.values()))
        for dev in devs:                    # the VLAN interface (eth0.20), if it is one and not there yet
            if "." in dev and self.net.read("ip", "link", "show", dev).returncode != 0:
                parent, vid = dev.rsplit(".", 1)
                self.net.change("ip", "link", "add", "link", parent, "name", dev, "type", "vlan", "id", vid)
            self.net.change("ip", "link", "set", dev, "up")
        # A reply that comes back on the other VLAN than the request left on is still a reply.
        for iface in ("all", "default", *devs):
            self.net.write(f"/proc/sys/net/ipv4/conf/{iface}/rp_filter", "0\n")
        # NetworkManager adding its own default route on these would undo every switch. Before the
        # addresses: modifying a device reapplies its profile, which drops addresses it does not list.
        if shutil.which("nmcli"):
            for dev in devs:
                self.net.change("nmcli", "device", "modify", dev, "ipv4.never-default", "yes", quiet=True)
        # A leftover 4G address on the Starlink port answers for the Orbit's subnet on the wrong VLAN.
        for g in self.gw.values():
            for other in self.gw.values():
                if other.dev == g.dev:
                    continue
                for cidr in self.addresses(g.dev):
                    if ipaddress.ip_interface(cidr).ip in other.network:
                        log.info("%s on %s belongs to %s's VLAN: removed", cidr, g.dev, other.name)
                        self.net.change("ip", "addr", "del", cidr, "dev", g.dev)
        self.ensure_addresses()

    def addresses(self, dev: str) -> list[str]:
        out = self.net.read("ip", "-4", "-o", "addr", "show", "dev", dev).stdout
        return [f.split()[3] for f in out.splitlines() if len(f.split()) > 3]

    def ensure_addresses(self) -> None:
        """This machine's address on each VLAN, and the cameras' routes. Again before every switch:
        NetworkManager reapplying a profile removes addresses it did not set."""
        for g in self.gw.values():
            if g.src not in (a.split("/")[0] for a in self.addresses(g.dev)):
                self.net.change("ip", "addr", "add", g.address, "dev", g.dev)
        home = self.gw[self.primary]
        for ip in self.cctv:
            self.net.change("ip", "route", "replace", f"{ip}/32", "dev", home.dev, "src", home.src)
        # The checks' own routes: a socket bound to a modem's interface looks in that modem's table.
        rules = self.net.read("ip", "rule", "show").stdout
        for g in self.gw.values():
            self.net.change("ip", "route", "replace", "default", "via", g.router, "dev", g.dev, "src", g.src,
                            "table", str(g.table), quiet=True)
            if f"oif {g.dev} lookup {g.table}" not in rules:
                self.net.change("ip", "rule", "add", "oif", g.dev, "lookup", str(g.table),
                                "priority", str(CHECK_RULE + g.index))

    def scan(self) -> None:
        """Who is on the switch: the Pi's scan_switch_devices, for the log."""
        for g in self.gw.values():
            self.net.read("ping", "-I", g.dev, "-c", "1", "-W", "1", g.router)
        for g in self.gw.values():
            seen = []
            for line in self.net.read("ip", "neigh", "show", "dev", g.dev).stdout.splitlines():
                f = line.split()
                if "lladdr" in f and f.index("lladdr") + 1 < len(f):
                    seen.append(f"{f[0]} ({f[f.index('lladdr') + 1]})")
            found = any(s.startswith(g.router + " ") for s in seen)
            log.info("%s on %s: router %s %s; neighbours: %s", g.name, g.dev, g.router,
                     "answers" if found else "DOES NOT ANSWER", ", ".join(seen) or "none")

    # ── routes ──────────────────────────────────────────────────────────────
    def _route(self, name: str) -> bool:
        g = self.gw[name]
        self.ensure_addresses()
        ours = {x.dev for x in self.gw.values()}
        for line in self.net.read("ip", "-4", "route", "show", "default").stdout.splitlines():
            f = line.split()
            dev = f[f.index("dev") + 1] if "dev" in f else ""
            metric = f[f.index("metric") + 1] if "metric" in f else "0"
            if (dev in ours and metric != str(ACTIVE_METRIC)) or int(metric) < ACTIVE_METRIC:
                spec = ["default"] + (["via", f[f.index("via") + 1]] if "via" in f else [])
                spec += (["dev", dev] if dev else []) + ["metric", metric]
                log.info("removing %s (it would decide instead of us)", line.strip())
                self.net.change("ip", "route", "del", *spec, quiet=True)
        # replace: the one default route of metric 5, whichever interface it was on
        if not self.net.change("ip", "route", "replace", "default", "via", g.router, "dev", g.dev,
                               "src", g.src, "metric", str(ACTIVE_METRIC)):
            log.error("no route via %s (%s on %s)", name, g.router, g.dev)
            return False
        self.net.change("ip", "route", "flush", "cache", quiet=True)
        self.set_dns(g)
        got = self.net.read("ip", "route", "get", "1.1.1.1").stdout.splitlines()
        log.info("default route: %s via %s on %s%s", name.upper(), g.router, g.dev,
                 f"  [kernel: {got[0].strip()}]" if got and not self.net.dry_run else "")
        return True

    def set_dns(self, g: Gateway) -> None:
        if not self.dns:
            return
        resolv = "/etc/resolv.conf"
        if os.path.islink(resolv) and "systemd" in os.path.realpath(resolv) and shutil.which("resolvectl"):
            self.net.change("resolvectl", "dns", g.dev, *self.dns, quiet=True)
            self.net.change("resolvectl", "domain", g.dev, "~.", quiet=True)
            return
        if shutil.which("chattr"):
            self.net.change("chattr", "-i", resolv, quiet=True)
        self.net.write(resolv, "".join(f"nameserver {d}\n" for d in self.dns))

    def switch(self, name: str, manual: bool, why: str) -> bool:
        if name not in self.gw:
            log.warning("unknown provider %r (have: %s)", name, ", ".join(self.gw))
            return False
        with self._lock:
            if not self._route(name):
                return False
            self.current = name
            self.manual = manual and name != self.primary
            self.event, self.since = why, time.monotonic()
            if self.manual:
                log.info("%s chosen by hand: stays until changed by hand", name.upper())
            return True

    # ── health ──────────────────────────────────────────────────────────────
    def check(self, name: str) -> bool:
        dev = self.gw[name].dev
        ok = False
        for host in PROBES:                 # TCP: the 4G carrier's NAT may drop ICMP
            try:
                with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
                    s.setsockopt(socket.SOL_SOCKET, SO_BINDTODEVICE, dev.encode())
                    s.settimeout(self.timeout_s)
                    s.connect(host)
                ok = True
                break
            except OSError:
                pass
        if not ok:
            for target in PINGS:
                r = self.net.read("ping", "-I", dev, "-c", "1", "-W", str(max(1, round(self.timeout_s))), target)
                if r.returncode == 0:
                    ok = True
                    break
        with self._lock:
            self.health[name], self.checked[name] = ok, time.monotonic()
        return ok

    def monitor(self) -> None:
        """The Pi's auto_failover_monitor: away after `fails` bad checks, back after `recover` good ones."""
        fails = good = 0
        while not self._stop.wait(self.interval_s):
            cur = self.current
            ok = self.check(cur)
            with self._lock:
                if self.current != cur:     # switched while checking: those counts were for another route
                    fails = good = 0
                    continue
                if ok:
                    fails = 0
                else:
                    fails += 1
                    if fails <= self.fails_to_switch:
                        log.warning("%s: no internet (%d/%d)", cur.upper(), fails, self.fails_to_switch)
                    backup = self.other(cur)
                    if fails >= self.fails_to_switch and self.health[backup] is False:
                        if fails == self.fails_to_switch:
                            log.warning("%s is down, and so is %s (its last check): staying until one is back",
                                        cur.upper(), backup.upper())
                    elif fails >= self.fails_to_switch:
                        log.warning("%s is down: over to %s", cur.upper(), backup.upper())
                        self.switch(backup, manual=False, why=f"auto: {cur} down")
                        fails = good = 0
                        continue
            if cur == self.primary or self.manual:
                good = 0
                continue
            ok = self.check(self.primary)
            with self._lock:
                if self.current != cur or self.manual:
                    good = 0
                    continue
                good = good + 1 if ok else 0
                if good >= self.recover_to_return:
                    log.info("%s is back: returning to it", self.primary.upper())
                    self.switch(self.primary, manual=False, why=f"auto: {self.primary} back")
                    good = 0

    def request(self, name: str, why: str) -> bool:
        """The operator's switch. Here, done before answering; the Wi-Fi mode answers first."""
        return self.switch(name, manual=True, why=why)

    def watch_standby(self) -> None:
        """The modem not in use, checked now and then, so the console can say whether it is there.
        Only while the monitor is not checking it itself."""
        while not self._stop.wait(max(10.0, 3 * self.interval_s)):
            for name in self.gw:
                if name != self.current and (self.current == self.primary or self.manual):
                    self.check(name)

    # ── the console's questions ─────────────────────────────────────────────
    def state(self) -> dict:
        now = time.monotonic()
        with self._lock:
            return {"provider": self.current, "manual": self.manual, "primary": self.primary,
                    "health": dict(self.health),
                    "checked_s": {n: round(now - t, 1) if t else None for n, t in self.checked.items()},
                    "event": self.event, "since_s": round(now - self.since, 1),
                    "devs": {n: g.dev for n, g in self.gw.items()}, "dry_run": self.net.dry_run}

    def serve(self, sock: socket.socket, port: int) -> None:
        log.info("listening on udp %d: {\"action\": \"switch_gateway\", \"provider\": %s} or {\"action\": \"status\"}",
                 port, " | ".join(f'"{n}"' for n in (getattr(self, "nets", None) or self.gw)))
        while not self._stop.is_set():
            try:
                data, addr = sock.recvfrom(2048)
            except OSError as e:
                log.warning("udp: %s", e)
                continue
            try:
                msg = json.loads(data.decode("utf-8").strip())
            except (UnicodeDecodeError, json.JSONDecodeError):
                log.warning("not JSON from %s: %r", addr[0], data[:80])
                continue
            if not isinstance(msg, dict):
                continue
            action, reply = msg.get("action"), {"ok": True}
            if action == "switch_gateway":
                provider = str(msg.get("provider", "")).lower()
                log.info("%s asks for %s", addr[0], provider.upper())
                reply["ok"] = self.request(provider, why=f"by hand from {addr[0]}")
                if not reply["ok"]:
                    reply["error"] = getattr(self, "refusal", "") or f"cannot switch to {provider!r}"
            elif action != "status":
                continue
            reply.update(self.state())
            try:
                sock.sendto(json.dumps(reply).encode(), addr)
            except OSError:
                pass


@dataclass
class WifiNet:
    name: str                # starlink / 4g
    profile: str             # the NetworkManager connection
    ssid: str = ""


class WifiSwitcher(Switcher):
    """Starlink <-> 4G as two Wi-Fi networks and one radio (the module doc, Wi-Fi mode)."""

    def __init__(self, net: Net, iface: str, nets: dict[str, WifiNet], primary: str, interval_s: float,
                 fails: int, timeout_s: float, connect_s: float = 40.0, rejoin_s: float = 60.0) -> None:
        super().__init__(net, {}, primary, [], [], interval_s, fails, 0, timeout_s)
        self.iface, self.nets, self.connect_s, self.rejoin_s = iface, nets, connect_s, rejoin_s
        self.health = {n: None for n in nets}
        self.checked = {n: 0.0 for n in nets}
        self.in_range: dict[str, bool | None] = {n: None for n in nets}
        self.switching, self.refusal, self.on = "", "", ""
        self._switch_lock = threading.Lock()
        self._last_rejoin = 0.0

    def other(self, name: str) -> str:
        return next((n for n in self.nets if n != name), name)

    # ── NetworkManager ──────────────────────────────────────────────────────
    def active(self) -> str:
        """The profile the radio is on now ('' for none)."""
        r = self.net.read("nmcli", "-g", "GENERAL.CONNECTION", "device", "show", self.iface)
        return r.stdout.strip() if r.returncode == 0 else ""

    def provider_of(self, profile: str) -> str:
        return next((n for n, w in self.nets.items() if w.profile == profile), "")

    def scan_ssids(self, rescan: bool) -> set:
        r = self.net.read("nmcli", "-t", "-f", "SSID", "device", "wifi", "list", "ifname", self.iface,
                          "--rescan", "yes" if rescan else "no")
        seen = {line.replace("\\:", ":") for line in r.stdout.splitlines() if line}
        with self._lock:
            for n, w in self.nets.items():
                self.in_range[n] = w.ssid in seen if r.returncode == 0 else None
        return seen

    # ── at start ────────────────────────────────────────────────────────────
    def setup(self) -> None:
        for n, w in self.nets.items():
            r = self.net.read("nmcli", "-g", "802-11-wireless.ssid,ipv4.method", "connection", "show", w.profile)
            if r.returncode != 0:
                raise SystemExit(f"{n}: no NetworkManager profile {w.profile!r} (nmcli connection show)")
            ssid, method = (r.stdout.splitlines() + ["", ""])[:2]
            w.ssid = ssid.strip()
            log.info("%s = Wi-Fi %r (profile %r, IPv4 %s)", n.upper(), w.ssid, w.profile, method.strip())

    def scan(self) -> None:
        seen = self.scan_ssids(rescan=True)
        log.info("in range: %s; the radio is on %r", ", ".join(f"{n.upper()} {'yes' if w.ssid in seen else 'NO'}"
                 for n, w in self.nets.items()), self.active() or "nothing")

    def start(self, initial: str) -> None:
        """At start: stay on a provider the radio is already on; anything else, join `initial`."""
        on = self.active()
        prov = self.provider_of(on)
        if prov:
            with self._lock:
                self.current, self.on = prov, on
                self.event, self.since = "at start (already on it)", time.monotonic()
            log.info("already on %s (%s): staying", prov.upper(), on)
            return
        log.info("the radio is on %r, not Starlink or 4G: joining %s", on or "nothing", initial.upper())
        self.switch(initial, manual=False, why="at start")

    # ── switching ───────────────────────────────────────────────────────────
    def switch(self, name: str, manual: bool, why: str) -> bool:
        if name not in self.nets:
            log.warning("unknown provider %r (have: %s)", name, ", ".join(self.nets))
            return False
        with self._switch_lock:
            w, before = self.nets[name], self.active()
            with self._lock:
                self.switching = name
            ok = before == w.profile
            if not ok:
                log.info("joining %s: Wi-Fi %r (%s)", name.upper(), w.ssid, why)
                t0 = time.monotonic()
                ok = self.net.change("nmcli", "--wait", str(int(self.connect_s)), "connection", "up", "id",
                                     w.profile, "ifname", self.iface)
                log.info("%s %s after %.0f s", name.upper(), "joined" if ok else "NOT joined", time.monotonic() - t0)
                if not ok and self.provider_of(before) and not self.net.dry_run:
                    log.warning("back to %r", before)    # not left without a network by a failed switch
                    self.net.change("nmcli", "--wait", str(int(self.connect_s)), "connection", "up", "id",
                                    before, "ifname", self.iface)
            with self._lock:
                self.switching = ""
                if ok:
                    self.current, self.on = name, w.profile
                    self.manual = manual and name != self.primary
                    self.event, self.since = why, time.monotonic()
                    for n in self.nets:                 # what was known about the one left is old now
                        if n != name:
                            self.health[n] = None
                    if self.manual:
                        log.info("%s chosen by hand: stays until changed by hand", name.upper())
                else:
                    self.event = f"could not join {name} ({why})"
            return ok

    def request(self, name: str, why: str) -> bool:
        """Answered first (the switch drops the link the answer would go over), then switched."""
        self.refusal = ""
        if name not in self.nets:
            self.refusal = f"unknown provider {name!r}"
            return False
        if self.switching:
            self.refusal = f"already switching to {self.switching}"
            return False
        if name == self.current and self.active() == self.nets[name].profile:
            with self._lock:
                self.manual = name != self.primary
                self.event, self.since = why, time.monotonic()
            return True
        with self._lock:
            self.switching = name
        threading.Thread(target=lambda: (time.sleep(0.5), self.switch(name, manual=True, why=why)),
                         name="switch", daemon=True).start()
        return True

    # ── health ──────────────────────────────────────────────────────────────
    def check(self, name: str) -> bool:
        ok = False
        for host in PROBES:
            try:
                with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
                    s.setsockopt(socket.SOL_SOCKET, SO_BINDTODEVICE, self.iface.encode())
                    s.settimeout(self.timeout_s)
                    s.connect(host)
                ok = True
                break
            except OSError:
                pass
        with self._lock:
            self.health[name], self.checked[name] = ok, time.monotonic()
        return ok

    def monitor(self) -> None:
        fails = 0
        while not self._stop.wait(self.interval_s):
            if self.switching:
                fails = 0
                continue
            on = self.active()
            prov = self.provider_of(on)
            with self._lock:
                if prov != self.current or on != self.on:
                    log.warning("NetworkManager put the radio on %r by itself", on or "nothing")
                    self.current, self.on, self.manual = prov, on, False
                    self.event, self.since = f"NetworkManager: {on or 'no network'}", time.monotonic()
                    fails = 0
            if not prov:
                if time.monotonic() - self._last_rejoin >= self.rejoin_s:
                    self._last_rejoin = time.monotonic()
                    seen = self.scan_ssids(rescan=True)
                    for n in (self.primary, self.other(self.primary)):
                        if self.nets[n].ssid in seen and self.switch(n, manual=False, why=f"auto: off {on or 'all'}"):
                            break
                continue
            if self.check(prov):
                fails = 0
                continue
            fails += 1
            log.warning("%s: no internet (%d/%d)", prov.upper(), fails, self.fails_to_switch)
            if fails < self.fails_to_switch:
                continue
            backup = self.other(prov)
            seen = self.scan_ssids(rescan=True)
            if self.nets[backup].ssid not in seen:
                if fails == self.fails_to_switch:
                    log.warning("%s is down and %s is not in range: staying", prov.upper(), backup.upper())
                continue
            log.warning("%s is down: over to %s", prov.upper(), backup.upper())
            self.switch(backup, manual=False, why=f"auto: {prov} down")
            fails = 0

    def watch_standby(self) -> None:
        """Whether the other network is in range, now and then, from NetworkManager's last scan (no new scan: one
        takes the radio off its channel for a moment)."""
        while not self._stop.wait(max(10.0, 3 * self.interval_s)):
            self.scan_ssids(rescan=False)

    def state(self) -> dict:
        st = super().state()
        with self._lock:
            st.update({"mode": "wifi", "devs": {n: self.iface for n in self.nets}, "on": self.on,
                       "switching": self.switching, "in_range": dict(self.in_range),
                       "ssids": {n: w.ssid for n, w in self.nets.items()}})
        return st


def serve_http(sw: Switcher, port: int) -> None:
    """The console's two questions over HTTP, for pages that cannot send UDP (the APK's WebView, a phone browser)."""
    from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
    from urllib.parse import parse_qs, urlsplit

    class H(BaseHTTPRequestHandler):
        def log_message(self, *_a):
            pass

        def _send(self, code: int, body: dict) -> None:
            data = json.dumps(body).encode()
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.send_header("Access-Control-Allow-Origin", "*")
            self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def do_OPTIONS(self):
            self._send(204, {})

        def do_GET(self):
            u = urlsplit(self.path)
            if u.path.rstrip("/") in ("", "/status"):
                self._send(200, {"ok": True, **sw.state()})
            elif u.path == "/switch":
                self.do_POST()
            else:
                self._send(404, {"ok": False, "error": "GET /status, POST /switch?provider=starlink|4g"})

        def do_POST(self):
            u = urlsplit(self.path)
            if u.path != "/switch":
                self._send(404, {"ok": False, "error": "POST /switch?provider=starlink|4g"})
                return
            provider = (parse_qs(u.query).get("provider") or [""])[0].lower()
            who = self.client_address[0]
            log.info("%s asks for %s (http)", who, provider.upper())
            ok = sw.request(provider, why=f"by hand from {who}")
            reply = {"ok": ok}
            if not ok:
                reply["error"] = getattr(sw, "refusal", "") or f"cannot switch to {provider!r}"
            self._send(200, {**reply, **sw.state()})

    try:
        srv = ThreadingHTTPServer(("0.0.0.0", port), H)
    except OSError as e:
        log.warning("http %d: %s (the phone's switch will not work; --http-port 0 turns it off)", port, e)
        return
    log.info("listening on http %d: GET /status, POST /switch?provider=...", port)
    threading.Thread(target=srv.serve_forever, name="http", daemon=True).start()


def ask(host: str, port: int, what: str, timeout_s: float = 3.0) -> int:
    msg = {"action": "status"} if what == "status" else {"action": "switch_gateway", "provider": what}
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.settimeout(timeout_s)
        s.sendto(json.dumps(msg).encode(), (host, port))
        try:
            data, _ = s.recvfrom(4096)
        except socket.timeout:
            print(f"no answer from {host}:{port} (is the switcher running? journalctl -u ugv-gateway-switcher)",
                  file=sys.stderr)
            return 1
    reply = json.loads(data)
    print(json.dumps(reply, indent=2))
    return 0 if reply.get("ok") else 1


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--wifi", metavar="IFACE", help="Wi-Fi mode: Starlink and 4G are Wi-Fi networks this radio "
                    "joins (the DGX: wlP9s9); --dev, --vlan, --starlink, --4g, --cctv, --dns do not apply")
    ap.add_argument("--starlink-wifi", default="UGV", metavar="PROFILE", help="Wi-Fi mode: Starlink's NetworkManager profile")
    ap.add_argument("--4g-wifi", dest="lte_wifi", default="Tselhome-1837", metavar="PROFILE",
                    help="Wi-Fi mode: the 4G router's NetworkManager profile")
    ap.add_argument("--rejoin", type=float, default=60.0, help="Wi-Fi mode: seconds between tries to get back "
                    "onto Starlink / 4G when NetworkManager put the radio on something else")
    ap.add_argument("--dev", default="eth0", help="the port the switch is on (the Pi: eth0, the DGX: enP7s7)")
    ap.add_argument("--vlan", type=int, default=20, help="the 4G VLAN, tagged on --dev")
    ap.add_argument("--starlink", default="192.168.1.1,192.168.1.150/24", metavar="ROUTER,ADDR/NN",
                    help="Starlink's router, and this machine's address on its VLAN")
    ap.add_argument("--4g", dest="lte", default="192.168.8.1,192.168.8.150/24", metavar="ROUTER,ADDR/NN",
                    help="the Orbit's router, and this machine's address on its VLAN")
    ap.add_argument("--cctv", default="192.168.8.161,192.168.8.162,192.168.8.163",
                    help="cameras on the Starlink VLAN with 4G-looking addresses ('' = none)")
    ap.add_argument("--dns", default="1.1.1.1,8.8.8.8", help="'' = leave DNS alone")
    ap.add_argument("--initial", default="starlink", choices=("starlink", "4g"))
    ap.add_argument("--port", type=int, default=5005)
    ap.add_argument("--http-port", type=int, default=5006, help="the same over HTTP, for the phone (0 = off)")
    ap.add_argument("--interval", type=float, default=3.0, help="seconds between checks")
    ap.add_argument("--fails", type=int, default=2, help="failed checks in a row before failing over")
    ap.add_argument("--recover", type=int, default=3, help="good Starlink checks before returning to it")
    ap.add_argument("--timeout", type=float, default=2.0, help="per probe, seconds")
    ap.add_argument("--no-setup", action="store_true", help="use the interfaces and addresses as they are")
    ap.add_argument("--dry-run", action="store_true", help="log the changes instead of making them")
    ap.add_argument("--ask", metavar="status|starlink|4g", help="ask a running switcher, print its answer, exit")
    ap.add_argument("--host", default="127.0.0.1", help="with --ask: where it runs")
    args = ap.parse_args()

    if args.ask:
        return ask(args.host, args.port, args.ask.lower())

    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")
    if args.wifi:
        return main_wifi(args)
    if os.geteuid() != 0 and not args.dry_run:
        log.error("run it as root (it replaces the default route), or try --dry-run")
        return 1

    def gateway(name: str, spec: str, dev: str, index: int) -> Gateway:
        router, address = (x.strip() for x in spec.split(",", 1))
        ipaddress.ip_address(router), ipaddress.ip_interface(address)
        return Gateway(name, router, dev, address, index)
    try:
        gws = {"starlink": gateway("starlink", args.starlink, args.dev, 0),
               "4g": gateway("4g", args.lte, f"{args.dev}.{args.vlan}" if args.vlan else args.dev, 1)}
    except ValueError as e:
        log.error("--starlink / --4g: ROUTER,ADDR/NN (%s)", e)
        return 1
    if not args.dry_run and Net.read("ip", "link", "show", args.dev).returncode != 0:
        log.error("no interface %s here (ip -br link)", args.dev)
        return 1

    # The port before anything is changed: a second switcher must stop here, not after it has
    # rerouted. No SO_REUSEADDR: with it a second one (a dry run next to the service) would bind the
    # same port and quietly take the console's messages.
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        sock.bind(("0.0.0.0", args.port))
    except OSError as e:
        log.error("udp %d: %s (another switcher? systemctl status ugv-gateway-switcher; or --port)", args.port, e)
        return 1

    sw = Switcher(Net(args.dry_run), gws, "starlink", [c for c in args.cctv.split(",") if c.strip()],
                  [d for d in args.dns.split(",") if d.strip()], args.interval, args.fails, args.recover,
                  args.timeout)
    if not args.no_setup:
        sw.setup()
    sw.scan()
    sw.switch(args.initial, manual=False, why="at start")
    threading.Thread(target=sw.monitor, name="monitor", daemon=True).start()
    threading.Thread(target=sw.watch_standby, name="standby", daemon=True).start()
    if args.http_port:
        serve_http(sw, args.http_port)
    try:
        sw.serve(sock, args.port)
    except KeyboardInterrupt:
        pass
    return 0


def main_wifi(args) -> int:
    if not shutil.which("nmcli"):
        log.error("Wi-Fi mode needs NetworkManager (nmcli)")
        return 1
    if Net.read("ip", "link", "show", args.wifi).returncode != 0:
        log.error("no interface %s here (ip -br link)", args.wifi)
        return 1
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        sock.bind(("0.0.0.0", args.port))
    except OSError as e:
        log.error("udp %d: %s (another switcher? --ask status; or --port)", args.port, e)
        return 1
    nets = {"starlink": WifiNet("starlink", args.starlink_wifi), "4g": WifiNet("4g", args.lte_wifi)}
    sw = WifiSwitcher(Net(args.dry_run), args.wifi, nets, "starlink", args.interval, args.fails, args.timeout,
                      rejoin_s=args.rejoin)
    sw.setup()
    sw.scan()
    sw.start(args.initial)
    threading.Thread(target=sw.monitor, name="monitor", daemon=True).start()
    threading.Thread(target=sw.watch_standby, name="standby", daemon=True).start()
    if args.http_port:
        serve_http(sw, args.http_port)
    try:
        sw.serve(sock, args.port)
    except KeyboardInterrupt:
        pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
