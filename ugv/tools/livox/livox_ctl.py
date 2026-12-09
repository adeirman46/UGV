#!/usr/bin/env python3
"""Command the Livox MID-360 over the network: no SDK, no build, any machine.

    livox_ctl.py discover [--iface IF]   which wired port it is on, at what address
    livox_ctl.py standby                 stop the scan motor
    livox_ctl.py normal                  start it
    livox_ctl.py reboot                  restart the sensor's firmware

Exit 0: the sensor accepted (discover: it answered). 1: refused, or no answer.
2: the Livox driver holds the UDP port this needs; stop it first.

This replaces livox_reboot.cpp, which linked the Livox SDK. That binary was
built on the x86 laptop. On the DGX (aarch64, no SDK on the host) it could not
run at all, so every "stop the scan motor" failed and the motor kept turning
after each run. The protocol is small, and livox_status.py already reads it.

The frame (Livox SDK2 / MID-360 protocol):
    24-byte header   0xAA, version 0, length u16, seq u32, cmd_id u16,
                     cmd_type u8 (0 request, 1 ack), sender_type u8 (0 host),
                     6 reserved, crc16 of bytes 0..17 (CCITT, init 0xFFFF),
                     crc32 of the data (zlib)
    0x0000 discovery   broadcast to UDP 56000. The ack: ret_code, dev_type,
                       serial[16], the sensor's IP[4], its command port
    0x0100 parameters  key_num u16, 2 reserved, then key u16, len u16, value.
                       Work mode is key 0x001A
    0x0200 reboot      u16 delay in ms
Every ack starts with ret_code; 0 means accepted.

STANDBY IS WAKEUP (2), NOT SLEEP (3). Livox's names read backwards: this unit
REFUSES Sleep (ret_code 3), and WakeUp is the low-power state with the motor
stopped (ret_code 0, work state WakeUp, no point packets after).

A firmware reboot is not a power cycle. This unit held
    work state ERROR, HMS 0x02100003 "scan module is abnormal"
through four power cycles, and one reboot request cleared it.
"""

import argparse
import errno
import json
import os
import random
import socket
import struct
import sys
import time
import zlib

HERE = os.path.dirname(os.path.abspath(__file__))
CONFIG = os.path.normpath(os.path.join(
    HERE, "..", "..", "src", "high_level", "sensing", "ugv_lidar", "config",
    "MID360_config.json"))

DISCOVERY_PORT = 56000
CMD_DISCOVERY, CMD_SET_PARAM, CMD_REBOOT = 0x0000, 0x0100, 0x0200
KEY_WORK_MODE = 0x001A
MODES = {"normal": 0x01, "standby": 0x02}   # kLivoxLidarNormal, kLivoxLidarWakeUp
DEV_TYPES = {9: "Mid360", 35: "Mid360s"}


def crc16(data):
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) if crc & 0x8000 else (crc << 1)
            crc &= 0xFFFF
    return crc


def frame(cmd_id, seq, data=b""):
    head = struct.pack("<BBHIHBB6s", 0xAA, 0, 24 + len(data), seq, cmd_id,
                       0, 0, b"\0" * 6)
    return (head + struct.pack("<H", crc16(head))
            + struct.pack("<I", zlib.crc32(data) & 0xFFFFFFFF) + data)


def ack_of(packet, cmd_id, seq=None):
    """The data of an ACK from the SENSOR for cmd_id, else None."""
    if len(packet) < 25 or packet[0] != 0xAA:
        return None
    _, _, _, got_seq, got_cmd, cmd_type, sender = struct.unpack_from(
        "<BBHIHBB", packet, 0)
    if got_cmd != cmd_id or cmd_type != 1 or sender != 1:
        return None                       # our own broadcast, looped back
    if seq is not None and got_seq != seq:
        return None
    return packet[24:]


def load_config(path):
    """Sensor IP and ports from the driver's own config, the one place they live."""
    with open(path) as f:
        cfg = json.load(f)
    section = next(v for v in cfg.values()
                   if isinstance(v, dict) and "lidar_net_info" in v)
    host = section["host_net_info"]
    host = host[0] if isinstance(host, list) else host
    return {
        "lidar_ip": cfg["lidar_configs"][0]["ip"],
        "lidar_cmd_port": section["lidar_net_info"]["cmd_data_port"],
        "host_ip": host.get("host_ip") or host.get("cmd_data_ip"),
        "host_cmd_port": host["cmd_data_port"],
    }


def wired_ifaces():
    """Real wired NICs with a link: a device symlink, no wifi, carrier 1."""
    out = []
    for name in sorted(os.listdir("/sys/class/net")):
        base = os.path.join("/sys/class/net", name)
        if not os.path.exists(os.path.join(base, "device")):
            continue
        if os.path.exists(os.path.join(base, "wireless")) or \
           os.path.exists(os.path.join(base, "phy80211")):
            continue
        try:
            with open(os.path.join(base, "carrier")) as f:
                if f.read().strip() != "1":
                    continue
        except OSError:
            continue
        out.append(name)
    return out


def discover(ifaces, timeout):
    """Broadcast discovery out of each port. Needs no address on the sensor's
    subnet (a ping does): that is what makes it the answer to "which port?"."""
    found = []
    for iface in ifaces:
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
        try:
            # Unprivileged since Linux 5.7, for a socket not yet bound.
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_BINDTODEVICE,
                            iface.encode())
            sock.bind(("", DISCOVERY_PORT))
        except OSError as exc:
            sock.close()
            if exc.errno == errno.EADDRINUSE:
                print(f"  UDP {DISCOVERY_PORT} is held: the Livox driver is "
                      "running. Stop it first.", file=sys.stderr)
                return None
            print(f"  {iface}: {exc}", file=sys.stderr)
            continue
        sock.settimeout(0.2)
        request = frame(CMD_DISCOVERY, random.getrandbits(32))
        end, next_send, seen = time.time() + timeout, 0.0, set()
        while time.time() < end:
            if time.time() >= next_send:
                sock.sendto(request, ("255.255.255.255", DISCOVERY_PORT))
                next_send = time.time() + 0.5
            try:
                packet, _ = sock.recvfrom(2048)
            except socket.timeout:
                continue
            data = ack_of(packet, CMD_DISCOVERY)
            if data is None or len(data) < 22:
                continue
            ip = ".".join(str(b) for b in data[18:22])
            if ip in seen:
                continue
            seen.add(ip)
            serial = data[2:18].split(b"\0")[0].decode("ascii", "replace")
            found.append((iface, ip, serial,
                          DEV_TYPES.get(data[1], f"type{data[1]}")))
        sock.close()
    return found


def command(cfg, cmd_id, data, timeout, resend):
    """Send one command from the host's command port; the ack's data, or an
    exit code (int) when the port cannot be had."""
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        # The SDK's own address and port: the sensor answers there.
        sock.bind((cfg["host_ip"], cfg["host_cmd_port"]))
    except OSError as exc:
        sock.close()
        if exc.errno == errno.EADDRINUSE:
            print(f"  UDP {cfg['host_cmd_port']} is held: the Livox driver is "
                  "running. Stop it first.", file=sys.stderr)
            return 2
        if exc.errno == errno.EADDRNOTAVAIL:
            print(f"  {cfg['host_ip']} is not on this machine. Give it to the "
                  "sensor's port:  ./scripts/run/module/lidar.sh --setup-net",
                  file=sys.stderr)
            return 1
        raise
    sock.settimeout(0.2)
    seq = random.getrandbits(32)
    request = frame(cmd_id, seq, data)
    end, next_send = time.time() + timeout, 0.0
    try:
        while time.time() < end:
            if time.time() >= next_send:
                sock.sendto(request, (cfg["lidar_ip"], cfg["lidar_cmd_port"]))
                # A work mode is idempotent and is resent until answered. A
                # reboot is sent once: a lost ack must not reboot it twice.
                next_send = time.time() + 1.0 if resend else end
            try:
                packet, _ = sock.recvfrom(2048)
            except socket.timeout:
                continue
            reply = ack_of(packet, cmd_id, seq)
            if reply is not None:
                return reply
    finally:
        sock.close()
    return None


def main():
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("action", choices=["discover", "standby", "normal", "reboot"])
    ap.add_argument("--iface", action="append",
                    help="discover: only this port (repeatable)")
    ap.add_argument("--timeout", type=float, default=None)
    ap.add_argument("--config", default=CONFIG)
    ap.add_argument("--ip", help="the sensor's address (default: from --config)")
    args = ap.parse_args()

    if args.action == "discover":
        ifaces = args.iface or wired_ifaces()
        if not ifaces:
            print("  no wired port has a link", file=sys.stderr)
            return 1
        found = discover(ifaces, args.timeout or 2.0)
        if found is None:
            return 2
        for iface, ip, serial, kind in found:
            print(f"{iface} {ip} {serial} {kind}")
        return 0 if found else 1

    cfg = load_config(args.config)
    if args.ip:
        cfg["lidar_ip"] = args.ip
    if args.action == "reboot":
        reply = command(cfg, CMD_REBOOT, struct.pack("<H", 100),
                        args.timeout or 5.0, resend=False)
    else:
        data = struct.pack("<HHHHB", 1, 0, KEY_WORK_MODE, 1, MODES[args.action])
        reply = command(cfg, CMD_SET_PARAM, data, args.timeout or 5.0, resend=True)

    if isinstance(reply, int):
        return reply
    if reply is None:
        print(f"  no answer from {cfg['lidar_ip']}", file=sys.stderr)
        return 1
    ret = reply[0] if reply else -1
    if ret == 0:
        print(f"  {cfg['lidar_ip']} accepted {args.action} (ret_code 0)")
        return 0
    print(f"  {cfg['lidar_ip']} REFUSED {args.action} (ret_code {ret})",
          file=sys.stderr)
    return 1


if __name__ == "__main__":
    sys.exit(main())
