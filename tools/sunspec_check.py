#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-or-later
"""Check the SunSpec inverter of OpenDTU the way Victron's dbus-fronius reads it.

    sunspec_check.py HOST [--port 502] [--unit 126] [--limit PERCENT]

Walks the SunSpec model chain, prints the values dbus-fronius uses and tells
whether it would detect the inverter and offer power limiting. With --limit the
power limit is written, read back and disabled again - this throttles the
inverters for a moment.
"""
import argparse
import math
import socket
import struct
import sys

PROBLEMS = []


def problem(text):
    PROBLEMS.append(text)
    print(f"  !! {text}")


class Modbus:
    def __init__(self, host, port, unit):
        self.sock = socket.create_connection((host, port), timeout=5)
        self.unit = unit
        self.tid = 0

    def _request(self, pdu):
        self.tid = (self.tid + 1) & 0xFFFF
        self.sock.sendall(struct.pack(">HHHB", self.tid, 0, len(pdu) + 1, self.unit) + pdu)
        header = self._receive(7)
        length = struct.unpack(">H", header[4:6])[0]
        body = self._receive(length - 1)
        if body[0] & 0x80:
            raise IOError(f"Modbus exception {body[1]}")
        return body

    def _receive(self, count):
        data = b""
        while len(data) < count:
            chunk = self.sock.recv(count - len(data))
            if not chunk:
                raise IOError("connection closed")
            data += chunk
        return data

    def read(self, addr, count):
        regs = []
        while count > 0:
            part = min(count, 120)
            body = self._request(struct.pack(">BHH", 3, addr, part))
            if body[1] != part * 2:
                raise IOError(f"expected {part * 2} bytes, got {body[1]}")
            regs += struct.unpack(f">{part}H", body[2:2 + part * 2])
            addr += part
            count -= part
        return regs

    def write(self, addr, values):
        self._request(struct.pack(f">BHHB{len(values)}H", 16, addr, len(values), len(values) * 2, *values))


def string(regs):
    return struct.pack(f">{len(regs)}H", *regs).split(b"\0")[0].decode("ascii", "replace").strip()


def float32(regs, idx):
    return struct.unpack(">f", struct.pack(">HH", regs[idx], regs[idx + 1]))[0]


def sunssf(reg):
    value = struct.unpack(">h", struct.pack(">H", reg))[0]
    return None if value == -32768 else value


def scaled(reg, sf):
    return math.nan if reg == 0xFFFF or sf is None else reg * 10.0 ** sf


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("host")
    parser.add_argument("--port", type=int, default=502)
    parser.add_argument("--unit", type=int, default=126)
    parser.add_argument("--limit", type=float, help="write this power limit (percent), read it back and disable it")
    args = parser.parse_args()

    bus = Modbus(args.host, args.port, args.unit)

    base = None
    for candidate in (40000, 50000, 0):
        try:
            if string(bus.read(candidate, 2)) == "SunS":
                base = candidate
                break
        except IOError:
            pass
    if base is None:
        sys.exit(f"No SunSpec header found for unit {args.unit}")
    print(f"SunSpec header at {base}")

    serial = ""
    phases = 0
    rated_power = math.nan
    limit_addr = None
    limit_sf = None

    addr = base + 2
    while True:
        model, length = bus.read(addr, 2)
        if model == 0xFFFF:
            if length != 0:
                problem(f"end marker has length {length} instead of 0")
            break
        print(f"Model {model} at {addr}, length {length}")
        regs = bus.read(addr, length + 2)

        if model == 1:
            serial = string(regs[50:66])
            print(f"  manufacturer '{string(regs[2:18])}', model '{string(regs[18:34])}', "
                  f"version '{string(regs[42:50])}', serial '{serial}'")
            if not serial:
                problem("empty serial number - dbus-fronius ignores the device")
        elif model in (111, 112, 113):
            phases = model % 10
            if length != 60:
                problem(f"length {length} instead of 60 - dbus-fronius reads 62 registers")
            power = float32(regs, 22)
            print(f"  power {power:.1f} W, energy {float32(regs, 32):.0f} Wh, frequency {float32(regs, 24):.2f} Hz, "
                  f"DC power {float32(regs, 38):.1f} W, state {regs[48]}")
            print(f"  current total {float32(regs, 2):.2f} A")
            for phase in range(phases):
                print(f"  L{phase + 1}: {float32(regs, 4 + 2 * phase):.2f} A, {float32(regs, 16 + 2 * phase):.1f} V")
            if not math.isfinite(power):
                problem("power is not a number - dbus-fronius skips the whole reading")
            if not float32(regs, 32) > 0:
                print("  note: no energy counter yet, dbus-fronius keeps its last value")
        elif model == 120:
            rated_power = scaled(regs[3], sunssf(regs[4]))
            print(f"  rated power {rated_power:.0f} W")
        elif model == 123:
            limit_addr = addr
            limit_sf = sunssf(regs[23])
            print(f"  limit {scaled(regs[5], limit_sf):.1f} %, timeout {regs[7]} s, enabled {regs[9]}, scale factor {limit_sf}")
            if limit_sf is None:
                problem("no scale factor for the power limit")
        elif model == 160:
            count = regs[8]
            print(f"  {count} trackers" + (", dbus-fronius uses the first 6" if count > 6 else ""))
            for i in range(count):
                block = regs[10 + 20 * i:30 + 20 * i]
                print(f"  {block[0]:2d} '{string(block[1:9])}': {scaled(block[9], sunssf(regs[2])):.2f} A, "
                      f"{scaled(block[10], sunssf(regs[3])):.1f} V, {scaled(block[11], sunssf(regs[4])):.1f} W")
        addr += length + 2

    print()
    detected = bool(serial) and phases > 0
    limiter = detected and limit_addr is not None and limit_sf is not None and rated_power > 0
    print(f"dbus-fronius detects the inverter: {'yes' if detected else 'NO'}")
    print(f"dbus-fronius offers power limiting: {'yes' if limiter else 'NO'}")
    if detected and not limiter:
        if limit_addr is None:
            print("  model 123 is missing - is 'Allow power limiting via Modbus' enabled?")
        if not rated_power > 0:
            print("  rated power is unknown - the inverters did not report it yet")

    if args.limit is not None:
        if limit_addr is None or limit_sf is None:
            sys.exit("Cannot write a limit without model 123")
        print(f"\nWriting limit {args.limit} % like dbus-fronius")
        raw = round(args.limit / 10.0 ** limit_sf)
        bus.write(limit_addr + 5, [raw, 0, 120, 0, 1])
        regs = bus.read(limit_addr, 26)
        if regs[5] != raw or regs[9] != 1:
            problem(f"read back limit {regs[5]} enabled {regs[9]}, expected {raw} enabled 1")
        else:
            print("  limit read back and enabled")
        bus.write(limit_addr + 9, [0])
        if bus.read(limit_addr + 9, 1)[0] != 0:
            problem("limit is still enabled after disabling it")
        else:
            print("  limit disabled again")

    if PROBLEMS:
        sys.exit(f"\n{len(PROBLEMS)} problem(s) found")


if __name__ == "__main__":
    main()
