#!/usr/bin/env python3
"""Exercise the OBDLink EX emulator the way FORScan does.

USB example:
  python3 tools/test_obdlink_emulation.py --port /dev/cu.usbmodem1101

Wi-Fi example (join FORScan-EX-xxxx, passphrase 12345678, first):
  python3 tools/test_obdlink_emulation.py --host 192.168.0.10 --tcp-port 35000

Without a vehicle the CAN requests are expected to answer NO DATA, CAN ERROR,
or UNABLE TO CONNECT. Pass --require-can when a bus is looped back or a
vehicle is connected and those requests must return payload bytes.
"""

from __future__ import annotations

import argparse
import socket
import sys
import time


ELM_ID = "ELM327 v1.4b"
STN_FW = "STN2232 v5.10.3"
STN_HW = "OBDLink EX r2.7.1"


class Adapter:
    def __init__(self, reader, writer):
        self._read = reader
        self._write = writer
        self.buffer = ""

    def send(self, command: str, timeout: float = 2.0) -> str:
        self._write((command + "\r").encode("ascii"))
        return self.read_until_prompt(timeout)

    def read_until_prompt(self, timeout: float) -> str:
        deadline = time.time() + timeout
        while ">" not in self.buffer:
            if time.time() > deadline:
                raise TimeoutError(f"no prompt, buffer={self.buffer!r}")
            chunk = self._read(min(0.2, max(0.01, deadline - time.time())))
            if chunk:
                self.buffer += chunk.decode("ascii", errors="replace")
        prompt = self.buffer.index(">")
        text = self.buffer[:prompt]
        self.buffer = self.buffer[prompt + 1 :]
        lines = [line.strip() for line in text.replace("\r", "\n").split("\n")]
        return "\n".join(line for line in lines if line)


def open_serial(port: str, baud: int) -> Adapter:
    import serial

    link = serial.Serial(port, baud, timeout=0.2)

    def read(timeout: float) -> bytes:
        link.timeout = timeout
        return link.read(4096)

    def write(data: bytes) -> None:
        link.write(data)
        link.flush()

    time.sleep(0.3)
    return Adapter(read, write)


def open_tcp(host: str, port: int) -> Adapter:
    sock = socket.create_connection((host, port), timeout=5)
    sock.settimeout(0.2)

    def read(timeout: float) -> bytes:
        sock.settimeout(timeout)
        try:
            return sock.recv(4096)
        except socket.timeout:
            return b""

    def write(data: bytes) -> None:
        sock.sendall(data)

    return Adapter(read, write)


def expect(response: str, *needles: str) -> None:
    folded = response.replace(" ", "").upper()
    for needle in needles:
        if needle.replace(" ", "").upper() in folded:
            return
    raise AssertionError(f"expected one of {needles!r}, got {response!r}")


def run(adapter: Adapter, require_can: bool, do_baud: bool) -> None:
    banner = adapter.read_until_prompt(2.0)
    expect(banner, ELM_ID)

    expect(adapter.send("ATE0"), "OK")
    expect(adapter.send("ATL0"), "OK")
    expect(adapter.send("ATS0"), "OK")
    expect(adapter.send("ATH0"), "OK")
    expect(adapter.send("ATI"), ELM_ID)
    expect(adapter.send("STI"), STN_FW)
    expect(adapter.send("STDI"), STN_HW)
    expect(adapter.send("VTI"), "?")
    pps = adapter.send("ATPPS")
    expect(pps, "03:19")
    sn = adapter.send("STSN")
    if not sn.startswith("2232") or len(sn.strip()) < 12:
        raise AssertionError(f"unexpected serial {sn!r}")

    expect(adapter.send("ATSP6"), "OK")
    expect(adapter.send("ATDP"), "CAN 11/500")
    expect(adapter.send("STP53"), "OK")
    expect(adapter.send("STPR"), "53")
    expect(adapter.send("STPBR500000"), "OK")
    expect(adapter.send("STPBRR"), "500000")
    expect(adapter.send("STCAFCP7E0,7E8"), "OK")
    expect(adapter.send("STCSEGR1"), "OK")
    expect(adapter.send("STCSEGT1"), "OK")
    expect(adapter.send("ATCAF1"), "OK")

    can = adapter.send("0100", timeout=3.0)
    if require_can:
        if any(token in can for token in ("NO DATA", "CAN ERROR", "UNABLE", "?")):
            raise AssertionError(f"CAN request failed: {can!r}")
    else:
        expect(can, "NO DATA", "CAN ERROR", "UNABLE TO CONNECT", "41", "7F")

    stpx = adapter.send("STPXd:22F190,r:1", timeout=3.0)
    if require_can:
        if "NO DATA" in stpx or "CAN ERROR" in stpx:
            raise AssertionError(f"STPX failed: {stpx!r}")
    else:
        expect(stpx, "NO DATA", "CAN ERROR", "UNABLE TO CONNECT", "62", "7F")

    data = adapter.send("STPXh:7E0,l:2,r:1", timeout=1.0)
    expect(data, "DATA>")
    follow = adapter.send("0100", timeout=3.0)
    if require_can:
        if "NO DATA" in follow or "?" in follow:
            raise AssertionError(f"STPX l: failed: {follow!r}")
    else:
        expect(follow, "NO DATA", "CAN ERROR", "UNABLE TO CONNECT", "41", "7F")

    expect(adapter.send("STFPA7E8,7FF"), "OK")
    expect(adapter.send("STFPC"), "OK")
    expect(adapter.send("ATPC"), "OK")

    if do_baud:
        adapter._write(b"ATBRD02\r")
        time.sleep(0.2)
        seen = adapter.read_until_prompt(2.0)
        expect(seen, "OK", ELM_ID)
        adapter._write(b"\r")
        confirmed = adapter.read_until_prompt(2.0)
        expect(confirmed, "OK")
        expect(adapter.send("ATI"), ELM_ID)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", help="USB serial device")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--host", help="Wi-Fi adapter address")
    parser.add_argument("--tcp-port", type=int, default=35000)
    parser.add_argument("--require-can", action="store_true")
    parser.add_argument("--baud-switch", action="store_true")
    args = parser.parse_args()

    if not args.port and not args.host:
        print("No adapter selected. Pass --port or --host to run the handshake.")
        print("Command coverage: ATI STI STDI ATPPS ATSP6 STP53 STPBR STPX")
        return 0

    if args.port:
        adapter = open_serial(args.port, args.baud)
        label = args.port
    else:
        adapter = open_tcp(args.host, args.tcp_port)
        label = f"{args.host}:{args.tcp_port}"

    try:
        run(adapter, args.require_can, args.baud_switch)
    except (AssertionError, TimeoutError, OSError) as exc:
        print(f"FAIL {label}: {exc}")
        return 1
    print(f"PASS {label}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
