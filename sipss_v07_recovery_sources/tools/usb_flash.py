"""Write FW1 or FW2 over the SpeedyBee USB bootloader.

Usage:
  python usb_flash.py fw1 path\\to\\sipss_fw1.bin
  python usb_flash.py fw2 path\\to\\sipss_fw2.bin
  python usb_flash.py --port COM7 fw1 sipss_fw1.bin

Before running, send BOOT on UART2 (115200) or reset the board
while this script is already waiting.
"""

import struct
import sys
import time
import zlib

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    sys.exit("pip install pyserial")

SYNC = 0xA5
PING = 0x01
BEGIN = 0x10
DATA = 0x11
END = 0x12
ACTIVATE = 0x20
RESET = 0x21
CHUNK = 256


def crc16(data):
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def frame(cmd, seq, payload):
    body = bytes([cmd, seq, len(payload) & 0xFF, (len(payload) >> 8) & 0xFF]) + payload
    c = crc16(body)
    return bytes([SYNC]) + body + bytes([c & 0xFF, (c >> 8) & 0xFF])


class Boot:
    def __init__(self, port):
        self.ser = serial.Serial(port, 115200, timeout=0.05)
        self.buf = b""
        self.seq = 1
        time.sleep(0.2)
        self.ser.reset_input_buffer()

    def close(self):
        self.ser.close()

    def transact(self, cmd, payload, timeout):
        seq = self.seq & 0xFF
        self.seq += 1
        self.ser.write(frame(cmd, seq, payload))
        deadline = time.time() + timeout
        while time.time() < deadline:
            # Read only the number of bytes still required for this frame.
            # In particular, do not wait for 256 bytes when an ACK has 8.
            want = 1
            if len(self.buf) >= 5 and self.buf[0] == SYNC:
                total = 7 + self.buf[3] + (self.buf[4] << 8)
                want = max(1, min(256, total - len(self.buf)))
            elif self.buf and self.buf[0] == SYNC:
                want = 5 - len(self.buf)
            self.buf += self.ser.read(want)
            start = self.buf.find(bytes([SYNC]))
            if start < 0:
                self.buf = b""
                continue
            if start:
                self.buf = self.buf[start:]
            if len(self.buf) < 5:
                continue
            length = self.buf[3] | (self.buf[4] << 8)
            total = 1 + 4 + length + 2
            if len(self.buf) < total:
                continue
            raw = self.buf[:total]
            self.buf = self.buf[total:]
            body = raw[1:-2]
            got = raw[-2] | (raw[-1] << 8)
            if crc16(body) != got or body[0] != cmd or body[1] != seq:
                continue
            return body[4:]
        raise TimeoutError("no answer for command 0x%02X" % cmd)


def find_port(explicit):
    if explicit:
        return explicit
    deadline = time.time() + 70
    print("waiting for USB bootloader (VID 0483 PID 5740)")
    while time.time() < deadline:
        for port in list_ports.comports():
            if port.vid == 0x0483 and port.pid == 0x5740:
                return port.device
        time.sleep(0.3)
    raise SystemExit("bootloader COM port did not appear")


def main():
    args = sys.argv[1:]
    port = None
    if args and args[0] == "--port":
        port = args[1]
        args = args[2:]
    if len(args) != 2 or args[0] not in ("fw1", "fw2"):
        raise SystemExit("usage: usb_flash.py [--port COMx] fw1|fw2 file.bin")
    slot = 1 if args[0] == "fw1" else 2
    data = open(args[1], "rb").read()
    if not data:
        raise SystemExit("empty file")
    crc = zlib.crc32(data) & 0xFFFFFFFF
    name = find_port(port)
    print("port", name)
    boot = Boot(name)
    try:
        info = boot.transact(PING, b"", 2)
        print("boot version", info[0], "active", info[1], "fw1", info[2], "fw2", info[3])
        if info[0] != 1:
            raise SystemExit("Protocol v2: use sipss_console.py instead")
        payload = struct.pack("<BII", slot, len(data), crc)
        status = boot.transact(BEGIN, payload, 60)
        if status[0] != 0:
            raise SystemExit("erase rejected, status %d" % status[0])
        offset = 0
        while offset < len(data):
            chunk = data[offset:offset + CHUNK]
            status = boot.transact(DATA, struct.pack("<I", offset) + chunk, 5)
            if status[0] != 0:
                raise SystemExit("write failed at %d, status %d" % (offset, status[0]))
            offset += len(chunk)
            print("\r%u / %u" % (offset, len(data)), end="")
        print()
        status = boot.transact(END, bytes([slot]), 10)
        if status[0] != 0:
            raise SystemExit("check failed, status %d" % status[0])
        status = boot.transact(ACTIVATE, bytes([slot]), 5)
        if status[0] != 0:
            raise SystemExit("activate failed, status %d" % status[0])
        try:
            boot.transact(RESET, b"", 2)
        except TimeoutError:
            pass
        print("done, active", args[0])
    finally:
        boot.close()


if __name__ == "__main__":
    main()
