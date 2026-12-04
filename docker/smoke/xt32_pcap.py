#!/usr/bin/env python3
"""Synthetic PandarXT-32 recordings: fake_xt32.py's UDP packets written as a pcap file.

The smoke tier replays them through the image (RECORDING_FILE); the unit and regression tiers
build the same files in a temporary directory, so no recording is kept in the repository. Every
file is deterministic (the same bytes on every run), which the regression goldens rely on.

Each record is an Ethernet II frame (sensor MAC -> host MAC, IPv4, 20-byte header, UDP from the
sensor's port 10000 to PORT) holding one 1080-byte packet of fake_xt32.stream(). The record
timestamps follow the packets' own spacing (400 us); the SDK paces by the packets' own time and
never reads them.

Usage:
  xt32_pcap.py OUT --packets N [--port 2368] [--format pcap|pcapng|pcap-ns|pcap-be]
               [--linktype 1|113] [--vlan] [--snap N] [--cut] [--also-port P]
  xt32_pcap.py fixtures DIR      the files of tests/regression (and smoke step 3)
"""

from __future__ import annotations

import argparse
import os
import struct
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import fake_xt32  # noqa: E402

SENSOR_IP = bytes([192, 168, 1, 201])
HOST_IP = bytes([192, 168, 1, 100])
SENSOR_MAC = bytes.fromhex("00 0a 35 00 1e 53".replace(" ", ""))
HOST_MAC = bytes.fromhex("02 00 00 00 00 01".replace(" ", ""))
SENSOR_UDP_PORT = 10000
T0 = 1767225600  # 2026-01-01T00:00:00Z, the first record's time


def checksum(data: bytes) -> int:
    if len(data) % 2:
        data += b"\0"
    total = sum(struct.unpack(f"!{len(data) // 2}H", data))
    while total >> 16:
        total = (total & 0xFFFF) + (total >> 16)
    return ~total & 0xFFFF


def frame(payload: bytes, port: int, ident: int, vlan: bool = False, linktype: int = 1) -> bytes:
    udp = struct.pack("!HHHH", SENSOR_UDP_PORT, port, 8 + len(payload), 0) + payload
    ip = struct.pack("!BBHHHBBH4s4s", 0x45, 0, 20 + len(udp), ident & 0xFFFF, 0x4000, 64, 17, 0,
                     SENSOR_IP, HOST_IP)
    ip = ip[:10] + struct.pack("!H", checksum(ip)) + ip[12:]
    if linktype == 113:  # Linux cooked capture: packet type, ARPHRD_ETHER, address, protocol
        return struct.pack("!HHH8sH", 0, 1, 6, SENSOR_MAC + b"\0\0", 0x0800) + ip + udp
    if vlan:
        return HOST_MAC + SENSOR_MAC + struct.pack("!HHH", 0x8100, 7, 0x0800) + ip + udp
    return HOST_MAC + SENSOR_MAC + struct.pack("!H", 0x0800) + ip + udp


def records(count: int, port: int, also_port: int | None = None, **kw):
    """(seconds, microseconds, frame) for count packets of fake_xt32.stream()."""
    stream = fake_xt32.stream()
    for i in range(count):
        usec = i * fake_xt32.PKT_US
        dest = also_port if also_port is not None and i % 2 else port
        yield T0 + usec // 1_000_000, usec % 1_000_000, frame(next(stream), dest, i, **kw)


def write_pcap(path: Path, count: int, port: int = 2368, fmt: str = "pcap", linktype: int = 1,
               vlan: bool = False, snap: int = 65535, cut: bool = False,
               also_port: int | None = None) -> None:
    out = bytearray()
    if fmt == "pcapng":
        shb_body = struct.pack("<IHHq", 0x1A2B3C4D, 1, 0, -1)
        out += struct.pack("<II", 0x0A0D0D0A, 12 + len(shb_body)) + shb_body + \
            struct.pack("<I", 12 + len(shb_body))
        idb_body = struct.pack("<HHI", linktype, 0, snap)
        out += struct.pack("<II", 1, 12 + len(idb_body)) + idb_body + struct.pack("<I", 12 + len(idb_body))
        for sec, usec, data in records(count, port, also_port, vlan=vlan, linktype=linktype):
            ts = sec * 1_000_000 + usec
            body = struct.pack("<IIIII", 0, ts >> 32, ts & 0xFFFFFFFF, len(data), len(data))
            body += data + b"\0" * (-len(data) % 4)
            out += struct.pack("<II", 6, 12 + len(body)) + body + struct.pack("<I", 12 + len(body))
        path.write_bytes(bytes(out))
        return
    endian = ">" if fmt == "pcap-be" else "<"
    magic = 0xA1B23C4D if fmt == "pcap-ns" else 0xA1B2C3D4
    out += struct.pack(endian + "IHHiIII", magic, 2, 4, 0, 0, snap, linktype)
    for sec, usec, data in records(count, port, also_port, vlan=vlan, linktype=linktype):
        frac = usec * 1000 if fmt == "pcap-ns" else usec
        kept = data[:snap]
        out += struct.pack(endian + "IIII", sec, frac, len(kept), len(data)) + kept
    if cut:
        out = out[:-100]  # the last record's packet cut short, as a killed capture leaves it
    path.write_bytes(bytes(out))


def correction_csv(channels: int) -> bytes:
    """A synthetic angle-correction file in the format of the SDK's CSV files."""
    rows = ["Laser id,Elevation,Azimuth"]
    rows += [f"{c},{15 - c * 31 / (channels - 1):.3f},{(c % 4) * 0.01:.3f}" for c in range(1, channels + 1)]
    return ("\r\n".join(rows) + "\r\n").encode()


# The regression fixtures: name -> how it is written. Small (30 packets, 34 kB).
FIXTURES = {
    "xt32.pcap": dict(count=30),
    "xt32-2369.pcap": dict(count=30, port=2369),
    "xt32-vlan.pcap": dict(count=30, vlan=True),
    "xt32.pcapng": dict(count=30, fmt="pcapng"),
    "xt32-ns.pcap": dict(count=30, fmt="pcap-ns"),
    "xt32-sll.pcap": dict(count=30, linktype=113),
    "xt32-cut.pcap": dict(count=30, cut=True),
    "xt32-two-sensors.pcap": dict(count=30, also_port=2369),
}


def write_fixtures(directory: Path) -> None:
    directory.mkdir(parents=True, exist_ok=True)
    for name, how in FIXTURES.items():
        write_pcap(directory / name, **how)
    (directory / "xt32.csv").write_bytes(correction_csv(32))
    (directory / "xt16.csv").write_bytes(correction_csv(16))
    (directory / "jt128.csv").write_bytes(correction_csv(128))
    for path in directory.iterdir():
        os.chmod(path, 0o644)


def main(argv: list[str]) -> int:
    if len(argv) == 2 and argv[0] == "fixtures":
        write_fixtures(Path(argv[1]))
        return 0
    ap = argparse.ArgumentParser()
    ap.add_argument("out", type=Path)
    ap.add_argument("--packets", type=int, required=True)
    ap.add_argument("--port", type=int, default=2368)
    ap.add_argument("--format", choices=("pcap", "pcapng", "pcap-ns", "pcap-be"), default="pcap")
    ap.add_argument("--linktype", type=int, choices=(1, 113), default=1)
    ap.add_argument("--vlan", action="store_true")
    ap.add_argument("--snap", type=int, default=65535)
    ap.add_argument("--cut", action="store_true")
    ap.add_argument("--also-port", type=int)
    a = ap.parse_args(argv)
    write_pcap(a.out, a.packets, a.port, a.format, a.linktype, a.vlan, a.snap, a.cut, a.also_port)
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
