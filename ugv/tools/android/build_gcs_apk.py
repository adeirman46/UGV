#!/usr/bin/env python3
"""The operator console (ugv/tools/gcs/web) as an Android APK, built right here on the DGX: no Android SDK.

    python3 ugv/tools/android/build_gcs_apk.py                      -> dist/pindad_ugv_gcs.apk
    python3 ugv/tools/android/build_gcs_apk.py --verify FILE.apk    check an APK's v2 signature and alignment
    tailscale file cp dist/pindad_ugv_gcs.apk <phone>:              to the phone (Taildrop: its Downloads)

The app's icon and launch screen are the project's (icon/make_icons.py, into android/app/src/main/res/), put in
place of the shell's, file for file. On the phone it is the console itself: the cameras (ZOOM's lens pad too), the map and missions, the sticks,
E-STOP, and the 4G / STARLINK switch (over HTTP 5006 to gateway_switcher.py; the desktop app uses UDP 5005).
It connects to rosbridge on the DGX's Tailscale address, 100.65.48.79:9090, changeable in its settings.

Why not Gradle: the SDK's aapt2 is built for x86_64 only, and this machine is ARM64. Nothing Android-side has to
change when the console does, though: the APK's Java part is a Capacitor WebView (cleartext ws:// allowed, the
screen kept on, landscape) that shows assets/public/index.html. So the Java part comes from dist/pindad_ugv_v1.apk
(the tablet app's Gradle build, ugv/tools/android/README.md) and only assets/public/ is replaced. Then:
  * zip alignment: stored entries start on 4 bytes (resources.arsc must, from Android 11);
  * APK Signature Scheme v2 (Android 7 and up), written out here with the cryptography package: the chunked
    SHA-256 of the entries, the central directory and the end record, signed RSA-2048 / SHA-256, in an APK
    Signing Block just before the central directory; then checked again from the file (--verify).
The key is kept in ~/.config/ugv/android/ (not in git), so every build is signed the same and the phone updates
the app in place. The old tablet APK (same app id, another key) must be uninstalled first, once.
"""

from __future__ import annotations

import argparse
import datetime
import hashlib
import io
import os
import struct
import sys
import zipfile
from pathlib import Path

from cryptography import x509
from cryptography.exceptions import InvalidSignature
from cryptography.hazmat.primitives import hashes, serialization
from cryptography.hazmat.primitives.asymmetric import padding, rsa
from cryptography.x509.oid import NameOID

REPO = Path(__file__).resolve().parents[3]
SHELL = REPO / "dist" / "pindad_ugv_v1.apk"
WEB = REPO / "ugv" / "tools" / "gcs" / "web"
OUT = REPO / "dist" / "pindad_ugv_gcs.apk"
# The app's icon and launch screen (icon/make_icons.py draws them there): the shell's own, Capacitor's blue X, are
# replaced by these, file for file (res/mipmap-hdpi/ic_launcher.png -> the APK's res/mipmap-hdpi-v4/ic_launcher.png).
RES = REPO / "ugv" / "tools" / "android" / "android" / "app" / "src" / "main" / "res"
ART = ("ic_launcher.png", "ic_launcher_round.png", "ic_launcher_foreground.png", "splash.png")
KEYDIR = Path.home() / ".config" / "ugv" / "android"

V2_BLOCK_ID = 0x7109871A
RSA_PKCS1_SHA256 = 0x0103          # RSASSA-PKCS1-v1_5 with SHA2-256, chunked SHA-256 digest
MAGIC = b"APK Sig Block 42"
CHUNK = 1 << 20
ALIGN_EXTRA_ID = 0xD935            # zipalign's own extra field: alignment, then padding
WEB_SKIP = {"LICENSE.txt"}


# ── the key ─────────────────────────────────────────────────────────────────
def key_and_cert():
    KEYDIR.mkdir(parents=True, exist_ok=True)
    kp, cp = KEYDIR / "gcs-key.pem", KEYDIR / "gcs-cert.der"
    if kp.exists() and cp.exists():
        return serialization.load_pem_private_key(kp.read_bytes(), None), cp.read_bytes()
    key = rsa.generate_private_key(public_exponent=65537, key_size=2048)
    name = x509.Name([x509.NameAttribute(NameOID.COMMON_NAME, "Pindad UGV GCS"),
                      x509.NameAttribute(NameOID.ORGANIZATION_NAME, "Pindad UGV")])
    now = datetime.datetime.now(datetime.timezone.utc)
    cert = (x509.CertificateBuilder().subject_name(name).issuer_name(name).public_key(key.public_key())
            .serial_number(x509.random_serial_number())
            .not_valid_before(now - datetime.timedelta(days=1))
            .not_valid_after(now + datetime.timedelta(days=365 * 30))
            .sign(key, hashes.SHA256()))
    der = cert.public_bytes(serialization.Encoding.DER)
    kp.write_bytes(key.private_bytes(serialization.Encoding.PEM, serialization.PrivateFormat.PKCS8,
                                     serialization.NoEncryption()))
    os.chmod(kp, 0o600)
    cp.write_bytes(der)
    print(f"new signing key: {kp} (keep it: the next build must be signed with it)")
    return key, der


# ── the zip ─────────────────────────────────────────────────────────────────
def _art(name: str, res: Path) -> bytes | None:
    """The project's own picture for an APK entry such as res/mipmap-hdpi-v4/ic_launcher.png, if it has one."""
    parts = name.split("/")
    if len(parts) != 3 or parts[0] != "res" or parts[2] not in ART:
        return None
    d = parts[1][:-3] if parts[1].endswith("-v4") else parts[1]
    f = res / d / parts[2]
    return f.read_bytes() if f.is_file() else None


def repack(shell: Path, web: Path, res: Path = RES) -> bytes:
    """The shell APK without its old signature and web page, with the console's and the project's icon and launch
    screen; stored entries aligned."""
    src = zipfile.ZipFile(shell)
    buf = io.BytesIO()
    dst = zipfile.ZipFile(buf, "w")

    def add(name: str, data: bytes, method: int) -> None:
        zi = zipfile.ZipInfo(name, date_time=(2026, 1, 1, 0, 0, 0))
        zi.compress_type, zi.create_system, zi.external_attr = method, 0, 0
        if method == zipfile.ZIP_STORED:
            align = 4096 if name.endswith(".so") else 4
            start = dst.start_dir + 30 + len(name.encode())        # where the extra field begins
            pad = (-(start + 6)) % align
            zi.extra = struct.pack("<HHH", ALIGN_EXTRA_ID, 2 + pad, align) + b"\0" * pad
        dst.writestr(zi, data)

    for info in src.infolist():
        n = info.filename
        if n.startswith("assets/public/") and not n.startswith(("assets/public/cordova",)):
            continue                                                # the tablet's page: replaced
        if n.startswith("META-INF/") and n.rsplit(".", 1)[-1].upper() in ("SF", "RSA", "DSA", "EC", "MF"):
            continue                                                # the old v1 signature
        art = _art(n, res)
        add(n, art if art is not None else src.read(n), info.compress_type)
    for path in sorted(web.rglob("*")):
        if path.is_file() and path.name not in WEB_SKIP:
            add("assets/public/" + path.relative_to(web).as_posix(), path.read_bytes(), zipfile.ZIP_DEFLATED)
    dst.close()
    return buf.getvalue()


def eocd(apk: bytes) -> tuple[int, int, int]:
    """(offset of the end record, central directory offset, its size)."""
    i = apk.rfind(b"PK\x05\x06", max(0, len(apk) - 22 - 0xFFFF))
    if i < 0:
        raise ValueError("not a zip: no end of central directory record")
    cd_size, cd_off = struct.unpack_from("<II", apk, i + 12)
    return i, cd_off, cd_size


# ── APK Signature Scheme v2 ─────────────────────────────────────────────────
def _lp(b: bytes) -> bytes:
    return struct.pack("<I", len(b)) + b


def _seq(items) -> bytes:
    return b"".join(_lp(x) for x in items)


def chunked_sha256(sections) -> bytes:
    chunks = []
    for sec in sections:
        for o in range(0, len(sec), CHUNK):
            c = sec[o:o + CHUNK]
            chunks.append(hashlib.sha256(b"\xa5" + struct.pack("<I", len(c)) + c).digest())
    return hashlib.sha256(b"\x5a" + struct.pack("<I", len(chunks)) + b"".join(chunks)).digest()


def sign_v2(apk: bytes, key, cert_der: bytes) -> bytes:
    e_off, cd_off, cd_size = eocd(apk)
    if cd_off + cd_size != e_off:
        raise ValueError("the central directory does not end at the end record")
    entries, cd, end = apk[:cd_off], apk[cd_off:e_off], apk[e_off:]
    # The end record as digested names the block's offset as the central directory's: cd_off, as it is now.
    digest = chunked_sha256([entries, cd, end])
    pub = key.public_key().public_bytes(serialization.Encoding.DER, serialization.PublicFormat.SubjectPublicKeyInfo)
    signed_data = _seq([_seq([struct.pack("<I", RSA_PKCS1_SHA256) + _lp(digest)]),   # digests
                        _seq([cert_der]),                                              # certificates
                        b""])                                                          # additional attributes
    sig = key.sign(signed_data, padding.PKCS1v15(), hashes.SHA256())
    signer = _seq([signed_data, _seq([struct.pack("<I", RSA_PKCS1_SHA256) + _lp(sig)]), pub])
    value = _lp(_seq([signer]))
    pair = struct.pack("<QI", 4 + len(value), V2_BLOCK_ID) + value
    size = len(pair) + 8 + len(MAGIC)
    block = struct.pack("<Q", size) + pair + struct.pack("<Q", size) + MAGIC
    end = end[:16] + struct.pack("<I", cd_off + len(block)) + end[20:]
    return entries + block + cd + end


def verify(apk: bytes) -> list[str]:
    """What is wrong with the APK's v2 signature and alignment, read back from the bytes ([] = nothing)."""
    problems = []
    e_off, cd_off, cd_size = eocd(apk)
    if apk[cd_off - 16:cd_off] != MAGIC:
        return ["no APK Signing Block before the central directory"]
    size = struct.unpack_from("<Q", apk, cd_off - 24)[0]
    blk = cd_off - size - 8
    if blk < 0 or struct.unpack_from("<Q", apk, blk)[0] != size:
        return ["the APK Signing Block's two sizes differ"]
    pos, v2 = blk + 8, None
    while pos < cd_off - 24:
        ln, pid = struct.unpack_from("<QI", apk, pos)
        if pid == V2_BLOCK_ID:
            v2 = apk[pos + 12:pos + 8 + ln]
        pos += 8 + ln
    if v2 is None:
        return ["no v2 signature in the APK Signing Block"]

    def take(b: bytes, o: int) -> tuple[bytes, int]:
        n = struct.unpack_from("<I", b, o)[0]
        return b[o + 4:o + 4 + n], o + 4 + n

    signers, _ = take(v2, 0)
    signer, _ = take(signers, 0)
    signed_data, o = take(signer, 0)
    sigs, o = take(signer, o)
    pub_der, _ = take(signer, o)
    sig_pair, _ = take(sigs, 0)
    alg = struct.unpack_from("<I", sig_pair, 0)[0]
    sig, _ = take(sig_pair, 4)
    pub = serialization.load_der_public_key(pub_der)
    try:
        pub.verify(sig, signed_data, padding.PKCS1v15(), hashes.SHA256())
    except InvalidSignature:
        problems.append("the signature does not verify with the signer's public key")
    digests, o = take(signed_data, 0)
    certs, _ = take(signed_data, o)
    d_pair, _ = take(digests, 0)
    d_alg = struct.unpack_from("<I", d_pair, 0)[0]
    want, _ = take(d_pair, 4)
    cert_der, _ = take(certs, 0)
    cert_pub = x509.load_der_x509_certificate(cert_der).public_key().public_bytes(
        serialization.Encoding.DER, serialization.PublicFormat.SubjectPublicKeyInfo)
    if cert_pub != pub_der:
        problems.append("the certificate's key is not the signer's")
    if alg != RSA_PKCS1_SHA256 or d_alg != RSA_PKCS1_SHA256:
        problems.append(f"unexpected algorithms {alg:#x} / {d_alg:#x}")
    end = bytearray(apk[e_off:])
    end[16:20] = struct.pack("<I", blk)                     # as the verifier digests it: the block's offset
    if chunked_sha256([apk[:blk], apk[cd_off:e_off], bytes(end)]) != want:
        problems.append("the digest does not match the APK's contents")
    # alignment, and the zip itself
    z = zipfile.ZipFile(io.BytesIO(apk))
    for info in z.infolist():
        if info.compress_type != zipfile.ZIP_STORED:
            continue
        n_len, x_len = struct.unpack_from("<HH", apk, info.header_offset + 26)
        data = info.header_offset + 30 + n_len + x_len
        if data % (4096 if info.filename.endswith(".so") else 4):
            problems.append(f"{info.filename}: not aligned ({data})")
    bad = z.testzip()
    if bad:
        problems.append(f"{bad}: CRC does not match")
    if "resources.arsc" in z.namelist() and z.getinfo("resources.arsc").compress_type != zipfile.ZIP_STORED:
        problems.append("resources.arsc is compressed (Android 11+ refuses it)")
    return problems


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--shell", type=Path, default=SHELL, help="the APK whose Android part is reused")
    ap.add_argument("--web", type=Path, default=WEB, help="the console's page")
    ap.add_argument("--res", type=Path, default=RES, help="the Android project's res/: its icon and launch screen")
    ap.add_argument("--out", type=Path, default=OUT)
    ap.add_argument("--verify", type=Path, metavar="APK", help="only check this APK")
    args = ap.parse_args()
    if args.verify:
        problems = verify(args.verify.read_bytes())
        print("\n".join(problems) or f"{args.verify}: v2 signature and alignment OK")
        return 1 if problems else 0
    key, cert = key_and_cert()
    apk = sign_v2(repack(args.shell, args.web, args.res), key, cert)
    problems = verify(apk)
    if problems:
        print("NOT written, the signed APK does not check out:\n  " + "\n  ".join(problems), file=sys.stderr)
        return 1
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_bytes(apk)
    fp = hashlib.sha256(cert).hexdigest()
    print(f"{args.out} ({len(apk) / 1e6:.1f} MB): v2-signed, checked; certificate SHA-256 {fp[:16]}…")
    return 0


if __name__ == "__main__":
    sys.exit(main())
