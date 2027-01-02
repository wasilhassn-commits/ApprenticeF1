#!/usr/bin/env python3
"""Decode binary Telemetry_PackFrame packets and forward JSON to PlotJuggler (UDP 9872).

Examples:
  Sim:       python3 Tools/sim/telemetry_bridge.py --fields angle,raw_vel,ema_vel
  Blue Pill: python3 Tools/sim/telemetry_bridge.py --serial /dev/ttyUSB0 --fields angle,raw_vel,ema_vel
"""

import argparse
import importlib
import json
import socket
import struct
import sys

SYNC_0 = 0xAA
SYNC_1 = 0x55
MAX_CHANNELS = 8


class FrameDecoder:
    def __init__(self) -> None:
        self.buf = bytearray()
        self.bad_checksums = 0

    def feed(self, data: bytes) -> list[tuple[int, tuple[float, ...]]]:
        self.buf.extend(data)
        frames: list[tuple[int, tuple[float, ...]]] = []

        while len(self.buf) >= 3:
            if self.buf[0] != SYNC_0 or self.buf[1] != SYNC_1:
                idx = self.buf.find(bytes([SYNC_0]), 1)
                if idx < 0:
                    self.buf.clear()
                else:
                    del self.buf[:idx]
                continue

            count = self.buf[2]
            if count == 0 or count > MAX_CHANNELS:
                del self.buf[:2]
                continue

            frame_len = 8 + 4 * count
            if len(self.buf) < frame_len:
                break

            xsum = 0
            for b in self.buf[2 : frame_len - 1]:
                xsum ^= b

            if xsum != self.buf[frame_len - 1]:
                self.bad_checksums += 1
                del self.buf[:2]
                continue

            t_ms = struct.unpack_from("<I", self.buf, 3)[0]
            vals = struct.unpack_from(f"<{count}f", self.buf, 7)
            frames.append((t_ms, vals))
            del self.buf[:frame_len]

        return frames


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--udp-port", type=int, default=9873, help="Local UDP port for raw binary frames from sim_app")
    ap.add_argument("--serial", default=None, help="Serial device path (e.g. /dev/ttyUSB0) for Blue Pill")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--pj-host", default="127.0.0.1")
    ap.add_argument("--pj-port", type=int, default=9872, help="PlotJuggler UDP Server port")
    ap.add_argument("--fields", default="", help="Comma-separated channel names (e.g. angle,raw_vel,ema_vel)")
    ap.add_argument("--verbose", action="store_true")
    ap.add_argument("--csv", action="store_true", help="CSV output for Serial Studio")
    args = ap.parse_args()

    names = [n.strip() for n in args.fields.split(",") if n.strip()]
    pj_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    pj_dest = (args.pj_host, args.pj_port)
    decoder = FrameDecoder()

    def handle_bytes(chunk: bytes) -> None:
        prev_bad = decoder.bad_checksums
        for t_ms, vals in decoder.feed(chunk):
            pkt = {"t": round(t_ms / 1000.0, 4)}
            for i, v in enumerate(vals):
                key = names[i] if i < len(names) else f"ch{i}"
                pkt[key] = v
            line = ",".join(f"{v:.4f}" for v in vals) if args.csv else json.dumps(pkt, separators=(",", ":"))
            pj_sock.sendto((line + "\n").encode("utf-8"), pj_dest)
        if args.verbose and decoder.bad_checksums != prev_bad:
            print(f"[warn] dropped bad checksum (total={decoder.bad_checksums})", file=sys.stderr)

    try:
        if args.serial:
            serial = importlib.import_module("serial")
            print(f"Reading binary telemetry from {args.serial} @ {args.baud} -> PlotJuggler UDP {args.pj_host}:{args.pj_port}")
            with serial.Serial(args.serial, args.baud, timeout=0.05) as ser:
                while True:
                    chunk = ser.read(256)
                    if chunk:
                        handle_bytes(chunk)
        else:
            rx_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            rx_sock.bind(("127.0.0.1", args.udp_port))
            print(f"Forwarding binary UDP 127.0.0.1:{args.udp_port} -> PlotJuggler UDP {args.pj_host}:{args.pj_port}")
            while True:
                chunk, _ = rx_sock.recvfrom(1024)
                handle_bytes(chunk)
    except KeyboardInterrupt:
        print("\nStopped.")


if __name__ == "__main__":
    main()