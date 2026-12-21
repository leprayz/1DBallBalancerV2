"""Upload a compiled sketch (.hex) to the Mega / MKS Gen L over its stk500v2 bootloader.

Why: on this PC avrdude (Arduino IDE) fails with "stk500v2_getsync() timeout" although the bootloader
works: avrdude's own reset of the board does not start it reliably through the CH340. Here the board is
reset by opening the port (as the Serial Monitor does) and the bootloader is spoken to directly.

    python upload.py COM6 build/balancer.ino.hex
    python upload.py COM6 --build balancer      (compile with arduino-cli first, then upload)
"""

import argparse
import subprocess
import sys
import time
from pathlib import Path

import serial

PAGE = 256


def read_hex(path):
    mem = {}
    base = 0
    for line in Path(path).read_text().splitlines():
        line = line.strip()
        if not line.startswith(":"):
            continue
        b = bytes.fromhex(line[1:])
        n, addr, typ, data = b[0], (b[1] << 8) | b[2], b[3], b[4:4 + b[0]]
        if typ == 0:
            for k in range(n):
                mem[base + addr + k] = data[k]
        elif typ == 2:
            base = ((data[0] << 8) | data[1]) << 4
        elif typ == 4:
            base = ((data[0] << 8) | data[1]) << 16
        elif typ == 1:
            break
    if not mem:
        raise SystemExit("hex file is empty")
    top = max(mem) + 1
    image = bytearray(b"\xff" * top)
    for a, v in mem.items():
        image[a] = v
    return image


class Stk500v2:
    def __init__(self, port):
        self.s = serial.Serial(port, 115200, timeout=0.3)   # opening the port resets the board
        self.seq = 0

    def cmd(self, body, timeout=1.0):
        self.seq = (self.seq + 1) & 0xFF
        m = bytes([0x1B, self.seq, len(body) >> 8, len(body) & 0xFF, 0x0E]) + bytes(body)
        c = 0
        for b in m:
            c ^= b
        self.s.write(m + bytes([c]))
        end = time.time() + timeout
        buf = b""
        while time.time() < end:
            buf += self.s.read(max(1, self.s.in_waiting))
            i = buf.find(b"\x1b")
            if i >= 0 and len(buf) >= i + 5:
                n = (buf[i + 2] << 8) | buf[i + 3]
                if len(buf) >= i + 6 + n:
                    resp = buf[i + 5:i + 5 + n]
                    if resp[0] != body[0] or (len(resp) > 1 and resp[1] != 0):
                        raise IOError(f"command 0x{body[0]:02x} failed: {resp[:4].hex()}")
                    return resp
        raise TimeoutError(f"no answer to command 0x{body[0]:02x}")

    def sync(self):
        end = time.time() + 2.0
        while time.time() < end:
            try:
                r = self.cmd([0x01], timeout=0.15)
                return r[3:3 + r[2]].decode(errors="replace")
            except (TimeoutError, IOError):
                self.s.reset_input_buffer()
        raise SystemExit("bootloader does not answer (is another program using the port?)")

    def load_address(self, byte_addr):
        w = byte_addr // 2
        self.cmd([0x06, 0x80 | ((w >> 24) & 0x7F), (w >> 16) & 0xFF, (w >> 8) & 0xFF, w & 0xFF])

    def program(self, image):
        self.cmd([0x10, 0xC8, 0x64, 0x19, 0x20, 0x00, 0x53, 0x03, 0xAC, 0x53, 0x00, 0x00])
        for a in range(0, len(image), PAGE):
            page = image[a:a + PAGE]
            page += b"\xff" * (PAGE - len(page))
            self.load_address(a)
            self.cmd([0x13, PAGE >> 8, PAGE & 0xFF, 0xC1, 0x0A, 0x40, 0x4C, 0x20, 0x00, 0x00] + list(page))
            print(f"\rwriting {min(a + PAGE, len(image))}/{len(image)} bytes", end="", flush=True)
        print()
        for a in range(0, len(image), PAGE):
            n = min(PAGE, len(image) - a)
            self.load_address(a)
            r = self.cmd([0x14, n >> 8, n & 0xFF, 0x20])
            if bytes(r[2:2 + n]) != bytes(image[a:a + n]):
                raise SystemExit(f"verify failed at 0x{a:05x}")
            print(f"\rverifying {a + n}/{len(image)} bytes", end="", flush=True)
        print()
        self.cmd([0x11, 0x01, 0x01])          # leave programming mode: the sketch starts
        self.s.close()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("port", help="serial port, e.g. COM6")
    ap.add_argument("hex", nargs="?", help=".hex file")
    ap.add_argument("--build", metavar="SKETCH", help="compile this sketch folder with arduino-cli first")
    ap.add_argument("--cli", default=str(Path.home() / "AppData/Local/Programs/Arduino IDE/resources/app/lib/"
                                                         "backend/resources/arduino-cli.exe"),
                    help="path to arduino-cli (default: the one inside Arduino IDE 2)")
    args = ap.parse_args()
    hex_path = args.hex
    if args.build:
        sketch = Path(args.build)
        if not sketch.is_absolute():
            sketch = Path(__file__).parent / sketch
        out = sketch / "build"
        subprocess.run([args.cli, "compile", "--fqbn", "arduino:avr:mega:cpu=atmega2560",
                        "--output-dir", str(out), str(sketch)], check=True)
        hex_path = out / f"{sketch.name}.ino.hex"
    if not hex_path:
        ap.error("give a .hex file or --build")
    image = read_hex(hex_path)
    print(f"{hex_path}: {len(image)} bytes")
    b = Stk500v2(args.port)
    print("bootloader:", b.sync())
    b.program(image)
    print("done")


if __name__ == "__main__":
    sys.exit(main())
