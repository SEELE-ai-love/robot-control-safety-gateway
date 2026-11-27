#!/usr/bin/env python3
"""Workaround for PX4 v1.15.4 uxrce_dds_client.cpp:495 infinite while(_synchronize_timestamps) loop
when MicroXRCEAgent exits during initial timesync before _subs->init()."""
import serial, struct, sys, time

CRC_TABLE = []
for i in range(256):
    c = i
    for _ in range(8):
        c = (c >> 1) ^ 0xA001 if (c & 1) else (c >> 1)
    CRC_TABLE.append(c)

def crc16(data: bytes) -> int:
    c = 0
    for b in data:
        c = ((c >> 8) ^ CRC_TABLE[(c ^ b) & 0xFF]) & 0xFFFF
    return c

def stuff(data: bytes) -> bytes:
    out = bytearray()
    for b in data:
        if b in (0x7E, 0x7D):
            out.append(0x7D); out.append(b ^ 0x20)
        else:
            out.append(b)
    return bytes(out)

def unstuff(buf: bytes) -> bytes:
    out = bytearray(); esc = False
    for b in buf:
        if esc:
            out.append(b ^ 0x20); esc = False
        elif b == 0x7D:
            esc = True
        else:
            out.append(b)
    return bytes(out)

def build_frame(src: int, dst: int, payload: bytes) -> bytes:
    body = struct.pack("<BBH", src, dst, len(payload)) + payload + struct.pack("<H", crc16(payload))
    return b"\x7e" + stuff(body)

dev = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyUSB0"
baud = int(sys.argv[2]) if len(sys.argv) > 2 else 460800
ser = serial.Serial(dev, baud, timeout=0.002)
buf = bytearray(); replies = 0; broke_out = False; t0 = time.monotonic()
while time.monotonic() - t0 < 12.0:
    n = ser.in_waiting
    chunk = ser.read(n if n > 0 else 1)
    if chunk:
        buf.extend(chunk)
    while True:
        idx = buf.find(b"\x7e")
        if idx < 0:
            buf.clear(); break
        if idx > 0:
            del buf[:idx]
        nxt = buf.find(b"\x7e", 1)
        if nxt < 0:
            raw = unstuff(bytes(buf[1:]))
            if len(raw) >= 6:
                plen = struct.unpack("<H", raw[2:4])[0]
                if len(raw) >= 4 + plen + 2:
                    frame_raw = raw[:4 + plen + 2]; buf.clear()
                else:
                    break
            else:
                break
        else:
            frame_raw = unstuff(bytes(buf[1:nxt])); del buf[:nxt]
            if len(frame_raw) < 6:
                continue
            plen = struct.unpack("<H", frame_raw[2:4])[0]
            if len(frame_raw) < 4 + plen + 2:
                continue
        payload = frame_raw[4:4 + plen]
        if len(payload) == 16 and payload[0] == 0x81 and payload[4] == 0x0E:
            orig_ts = payload[8:16]
            now_ns = time.time_ns()
            t_bytes = struct.pack("<iI", now_ns // 1_000_000_000, now_ns % 1_000_000_000)
            reply = bytes([0x81, 0x00, 0x00, 0x00, 0x0F, 0x01, 0x18, 0x00]) + t_bytes + t_bytes + orig_ts
            ser.write(build_frame(0x00, 0x01, reply)); ser.flush()
            replies += 1
        elif len(payload) >= 5 and payload[4] != 0x0E:
            print(f"UNSTUCK after {replies} replies ({time.monotonic()-t0:.2f}s), next submsg=0x{payload[4]:02x}")
            broke_out = True; break
    if broke_out:
        break
ser.close()
print(f"unstick_6c_sync done: replies={replies}, broke_out={broke_out}")
